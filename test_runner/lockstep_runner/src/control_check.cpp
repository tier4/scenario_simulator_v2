// Copyright 2026 TIER IV, Inc. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Checks of the control side (control.hpp) with psim's parameter files: known inputs, expected
// outputs. No GPU, no simulator.
//
//   lockstep_control_check --config <autoware_launch config dir> --vehicle-info <vehicle_info.param.yaml>
//
// Exit code: the number of failed checks.

#include "lockstep_runner/control.hpp"
#include "lockstep_runner/check_support.hpp"
#include "lockstep_runner/seams.hpp"  // the header the runner includes with control.hpp

#include <autoware/mpc_lateral_controller/mpc_lateral_controller.hpp>
#include <autoware/trajectory_follower_base/input_data.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>

#include "lockstep_runner/control_compat.hpp"
#include "lockstep_runner/ros_compat.hpp"
#include <tf2/LinearMath/Quaternion.h>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>

#include <cmath>
#include <cstdio>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using lockstep_runner::check_support::check;
using lockstep_runner::check_support::expect;
using lockstep_runner::check_support::failures;
using lockstep_runner::Control;
using lockstep_runner::DiagnosticArray;
using lockstep_runner::DiagnosticStatus;
using lockstep_runner::MrmState;
using lockstep_runner::Nanoseconds;
using lockstep_runner::Trajectory;
using autoware_adapi_v1_msgs::msg::OperationModeState;

constexpr Nanoseconds ms = 1'000'000;
constexpr Nanoseconds epoch = 1'783'995'996'819'439'711;  // the bag time of scenario time 0 (m1-loop)
constexpr Nanoseconds control_period = 30 * ms;

void expect_near(double actual, double expected, double tolerance, const std::string & what)
{
  if (!(std::abs(actual - expected) <= tolerance)) {
    std::ostringstream s;
    s << what << ": " << actual << " (expected " << expected << " +- " << tolerance << ")";
    throw std::runtime_error(s.str());
  }
}

std::string num_str(double v)
{
  std::ostringstream s;
  s.precision(6);
  s << v;
  return s.str();
}

builtin_interfaces::msg::Time stamp(Nanoseconds t) { return rclcpp::Time(t, RCL_ROS_TIME); }

Control command(Nanoseconds t, double acceleration, double velocity, double steering)
{
  Control c;
  c.stamp = c.lateral.stamp = c.longitudinal.stamp = stamp(t);
  c.longitudinal.acceleration = static_cast<float>(acceleration);
  c.longitudinal.velocity = static_cast<float>(velocity);
  c.lateral.steering_tire_angle = static_cast<float>(steering);
  return c;
}

geometry_msgs::msg::Quaternion yaw_quaternion(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  geometry_msgs::msg::Quaternion out;
  out.x = q.x();
  out.y = q.y();
  out.z = q.z();
  out.w = q.w();
  return out;
}

// A straight trajectory along +x from x0 at speed v, points every dt seconds (temporal, as ML planner's).
Trajectory straight(Nanoseconds t, double x0, double y, double v, int points, double dt = 0.1)
{
  Trajectory trajectory;
  trajectory.header.stamp = stamp(t);
  trajectory.header.frame_id = "map";
  for (int i = 0; i < points; ++i) {
    autoware_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = x0 + v * dt * i;
    p.pose.position.y = y;
    p.pose.orientation = yaw_quaternion(0.0);
    p.longitudinal_velocity_mps = static_cast<float>(v);
    p.time_from_start = rclcpp::Duration::from_seconds(dt * i);
    trajectory.points.push_back(p);
  }
  return trajectory;
}

nav_msgs::msg::Odometry odometry(Nanoseconds t, double x, double y, double yaw, double v)
{
  nav_msgs::msg::Odometry o;
  o.header.stamp = stamp(t);
  o.header.frame_id = "map";
  o.child_frame_id = "base_link";
  o.pose.pose.position.x = x;
  o.pose.pose.position.y = y;
  o.pose.pose.orientation = yaw_quaternion(yaw);
  o.twist.twist.linear.x = v;
  return o;
}

geometry_msgs::msg::AccelWithCovarianceStamped accel(Nanoseconds t, double a)
{
  geometry_msgs::msg::AccelWithCovarianceStamped m;
  m.header.stamp = stamp(t);
  m.header.frame_id = "base_link";
  m.accel.accel.linear.x = a;
  return m;
}

std::uint8_t level_of(const DiagnosticArray & array, const std::string & task)
{
  for (const auto & s : array.status) {
    if (s.name == "control_validator: control_validation_" + task) return s.level;
  }
  throw std::runtime_error("no diagnostic " + task);
}

DiagnosticArray one_diag(Nanoseconds t, const std::string & name, std::uint8_t level)
{
  DiagnosticArray array;
  array.header.stamp = stamp(t);
  DiagnosticStatus s;
  s.name = name;
  s.level = level;
  array.status.push_back(s);
  return array;
}

struct Options
{
  std::string config;
  std::string vehicle_info;
};

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config") o.config = argv[++i];
    else if (arg == "--vehicle-info") o.vehicle_info = argv[++i];
  }
  if (o.config.empty() || o.vehicle_info.empty()) {
    throw std::runtime_error("usage: lockstep_control_check --config <dir> --vehicle-info <file>");
  }
  return o;
}
}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  try {
    options = parse(argc, argv);
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 100;
  }
  rclcpp::init(1, argv);
  const auto & config = options.config;
  const auto gate_file = config + "/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml";

  // ---------------------------------------------------------------- vehicle_cmd_gate
  lockstep_runner::GateParams gate_params;
  check("gate_params", [&] {
    gate_params = lockstep_runner::read_gate_params(gate_file, options.vehicle_info);
    const auto & n = gate_params.nominal;
    expect(n.vel_lim == 25.0, "vel_lim");
    expect(n.reference_speed_points == std::vector<double>({0.1, 0.3, 20.0, 30.0}), "reference_speed_points");
    expect(n.steer_rate_lim_for_steer_cmd == std::vector<double>(4, 0.34), "steer_rate_lim");
    expect(n.lon_acc_lim_for_lon_vel == std::vector<double>({5.0, 5.0, 5.0, 4.0}), "lon_acc_lim");
    expect(n.lon_jerk_lim_for_lon_acc == std::vector<double>({80.0, 5.0, 5.0, 4.0}), "lon_jerk_lim");
    expect(n.lat_acc_lim_for_steer_cmd == std::vector<double>(4, 1.5), "lat_acc_lim");
    expect(n.lat_jerk_lim_for_steer_cmd == std::vector<double>(4, 1.0), "lat_jerk_lim");
    expect(n.steer_cmd_lim == std::vector<double>({1.0, 1.0, 1.0, 0.8}), "steer_cmd_lim");
    expect(n.lat_jerk_lim_for_steer_rate == 1.0, "lat_jerk_lim_for_steer_rate");
    expect(n.wheel_base == 4.76012, "wheel_base " + num_str(n.wheel_base));
    expect(
      gate_params.on_transition.steer_rate_lim_for_steer_cmd == std::vector<double>({0.34, 0.2, 0.2, 0.2}),
      "on_transition steer_rate_lim");
    expect(gate_params.enable_cmd_limit_filter && gate_params.use_emergency_handling, "flags");
    expect(gate_params.stop_hold_acceleration == -1.5 && gate_params.stop_check_duration == 1.0, "stop");
    return "nominal and on_transition as vehicle_cmd_gate.param.yaml, wheel_base " + num_str(n.wheel_base);
  });

  // The first filter call has dt = 0 and returns the previous command (zeros unless seeded).
  check("gate_first_call_dt0", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    lockstep_runner::GateInputs in;
    in.command = command(epoch, 1.0, 5.0, 0.1);
    in.velocity = 5.0;
    const auto out = gate.filter(epoch, in);
    expect(out.longitudinal.acceleration == 0.0f && out.lateral.steering_tire_angle == 0.0f, "not held");
    return "acc " + num_str(out.longitudinal.acceleration) + ", steer " + num_str(out.lateral.steering_tire_angle);
  });

  // A step of +3 m/s^2 at 5 m/s: jerk limit 5 m/s^3 -> +0.15 per 30 ms, reaching 3 after 20 steps.
  check("gate_jerk_step_up", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 5.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 5.0;
    std::string trace;
    for (int k = 1; k <= 25; ++k) {
      const Nanoseconds t = epoch + k * control_period;
      in.command = command(t, 3.0, 5.0, 0.0);
      const auto out = gate.filter(t, in);
      expect_near(out.longitudinal.acceleration, std::min(3.0, 0.15 * k), 1e-5, "step " + std::to_string(k));
      expect(rclcpp::Time(out.stamp).nanoseconds() == t, "stamp kept");
      if (k <= 3 || k == 20) trace += num_str(out.longitudinal.acceleration) + " ";
    }
    expect(gate.is_filter_activated().is_activated_on_acceleration == false, "activated at the end");
    return "acc " + trace + "(k = 1, 2, 3, 20)";
  });

  // A step of -8 at 5 m/s: jerk 5 down to the acceleration limit -5.
  check("gate_jerk_step_down", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 5.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 5.0;
    double last = 0;
    for (int k = 1; k <= 40; ++k) {
      const Nanoseconds t = epoch + k * control_period;
      in.command = command(t, -8.0, 5.0, 0.0);
      last = gate.filter(t, in).longitudinal.acceleration;
      expect_near(last, std::max(-5.0, -0.15 * k), 1e-5, "step " + std::to_string(k));
    }
    return "settles at " + num_str(last);
  });

  // Below 0.1 m/s the jerk limit is 80: a step of 3 passes 2.4 in the first 30 ms.
  check("gate_jerk_at_standstill", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 0.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 0.05;
    in.command = command(epoch + control_period, 3.0, 1.0, 0.0);
    const auto out = gate.filter(epoch + control_period, in);
    expect_near(out.longitudinal.acceleration, 2.4, 1e-5, "acc");
    return "acc " + num_str(out.longitudinal.acceleration);
  });

  // A steering step to 0.3 rad at 5 m/s: the lateral jerk limit (1 m/s^3) is the tightest,
  // atan(0.03 * L / v^2) per step; it ends at the lateral acceleration limit atan(1.5 L / v^2).
  check("gate_steering", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 5.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 5.0;
    const double L = gate_params.nominal.wheel_base;
    double first = 0, steering = 0;
    for (int k = 1; k <= 200; ++k) {
      const Nanoseconds t = epoch + k * control_period;
      in.command = command(t, 0.0, 5.0, 0.3);
      in.steering = steering;  // the actual steering follows the command
      steering = gate.filter(t, in).lateral.steering_tire_angle;
      if (k == 1) first = steering;
    }
    expect_near(first, std::atan(0.03 * L / 25.0), 1e-6, "first step");
    expect_near(steering, std::atan(1.5 * L / 25.0), 1e-5, "limit");
    return "first step " + num_str(first) + " rad, settles at " + num_str(steering) + " rad (lat acc 1.5)";
  });

  // Not engaged: longitudinal stop command (0 m/s, -1.5 m/s^2), filtered (jerk 80 at standstill).
  check("gate_not_engaged", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 0.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 0.0;
    in.engaged = false;
    Control out;
    for (int k = 1; k <= 2; ++k) {
      in.command = command(epoch + k * control_period, 1.0, 3.0, 0.0);
      out = gate.filter(epoch + k * control_period, in);
    }
    expect_near(out.longitudinal.acceleration, -1.5, 1e-6, "acc");
    expect(out.longitudinal.velocity == 0.0f, "velocity");
    return "acc " + num_str(out.longitudinal.acceleration) + ", velocity " + num_str(out.longitudinal.velocity);
  });

  // In transition the on_transition filter applies: steer rate 0.2 rad/s above 0.3 m/s.
  check("gate_on_transition", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 1.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.velocity = 1.0;  // lat jerk limits are loose at 1 m/s
    in.in_transition = true;
    in.command = command(epoch + control_period, 0.0, 1.0, 0.3);
    const auto out = gate.filter(epoch + control_period, in);
    expect_near(out.lateral.steering_tire_angle, 0.2 * 0.03, 1e-6, "steer");
    return "steer " + num_str(out.lateral.steering_tire_angle) + " after 30 ms";
  });

  // AD API pause: paused and engaged -> longitudinal stop; the start request is read before it.
  check("gate_paused", [&] {
    lockstep_runner::VehicleCmdGate gate(gate_params);
    gate.seed(epoch, 0.0, 0.0, 0.0);
    lockstep_runner::GateInputs in;
    in.paused = true;
    in.command = command(epoch + control_period, 0.5, 2.0, 0.1);
    const auto out = gate.filter(epoch + control_period, in);
    expect(out.longitudinal.velocity == 0.0f, "velocity");
    expect_near(out.longitudinal.acceleration, -1.5, 1e-6, "acc");
    expect(gate.is_start_requested(), "start not requested");
    in.paused = false;
    in.command = command(epoch + 2 * control_period, -2.0, 0.0, 0.1);
    gate.filter(epoch + 2 * control_period, in);
    expect(!gate.is_start_requested(), "start requested at 0 m/s");
    return "paused: acc -1.5, velocity 0, start requested; command 0 m/s: not requested";
  });

  // MotionPause: pauses when the ego has stood for 1 s with no start request (on its 10 Hz timer),
  // resumes as soon as the gate's input asks to move.
  check("motion_pause", [&] {
    lockstep_runner::MotionPause motion;
    Nanoseconds pause_at = -1, resume_at = -1;
    motion.on_start_requested(epoch, false);
    for (Nanoseconds k = 0; k <= 300; ++k) {  // 10 ms steps
      const Nanoseconds t = epoch + k * 10 * ms;
      motion.observe(t, k < 50 ? 1.0 : 0.0);  // stops at 0.5 s
      if (k % 10 == 0 && motion.on_timer(t) && pause_at < 0) pause_at = t;
      if (k == 250) {
        if (!motion.on_start_requested(t, true)) resume_at = t;
      }
    }
    expect(pause_at == epoch + 1500 * ms, "pause at " + std::to_string((pause_at - epoch) * 1e-9));
    expect(resume_at == epoch + 2500 * ms && !motion.paused(), "resume");
    expect(motion.motion_state() == 3, "motion state " + std::to_string(motion.motion_state()));
    return "stopped at 0.5 s -> paused at 1.5 s (timer), start requested at 2.5 s -> resumed at once";
  });

  // ---------------------------------------------------------------- control_validator
  const std::vector<std::string> validator_files{
    config + "/control/control_validator/control_validator.param.yaml", options.vehicle_info};
  const auto run_validation = [&](
                                lockstep_runner::ControlValidation & v, int steps, double ego_v, double ego_yaw,
                                double ego_acc, double cmd_acc, double predicted_offset, bool autonomous,
                                Nanoseconds & t) {
    for (int k = 0; k < steps; ++k) {
      t += control_period;
      lockstep_runner::ControlValidationInputs in;
      in.control_cmd = command(t, cmd_acc, 5.0, 0.0);
      in.reference = straight(epoch, 0.0, 0.0, 5.0, 80);
      in.predicted = straight(t, 10.0, predicted_offset, 5.0, 50);
      in.kinematics = odometry(t, 10.0, 0.0, ego_yaw, ego_v);
      in.acceleration = accel(t, ego_acc);
      in.autonomous_control_enabled = autonomous;
      expect(v.validate(t, in), "validate waited");
    }
  };

  check("validator_waits_without_predicted", [&] {
    lockstep_runner::ControlValidation v(validator_files, epoch);
    lockstep_runner::ControlValidationInputs in;
    in.control_cmd = command(epoch, 0.0, 5.0, 0.0);
    in.reference = straight(epoch, 0.0, 0.0, 5.0, 80);
    expect(!v.validate(epoch, in), "validated without a predicted trajectory");
    const auto d = v.diagnostics(epoch);
#ifdef LR_CV_BOUNDARY
    constexpr size_t kTasks = 10;
#else
    constexpr size_t kTasks = 9;  // an underlay whose control_validator has no uncrossable boundary departure check
#endif
    expect(d.status.size() == kTasks, std::to_string(kTasks) + " tasks, got " + std::to_string(d.status.size()));
    for (const auto & s : d.status) expect(s.level == DiagnosticStatus::OK, s.name + " not OK");
    return "waits; " + std::to_string(d.status.size()) + " diagnostics OK";
  });

  // Rolling back: the vehicle speed LPF (gain 0.9) from 5 m/s with -1 m/s measured falls below
  // -0.5 at the 24th sample (-1 + 6 * 0.9^k < -0.5), against a forward target.
  check("validator_rolling_back", [&] {
    lockstep_runner::ControlValidation v(validator_files, epoch);
    Nanoseconds t = epoch;
    run_validation(v, 20, 5.0, 0.0, 0.0, 0.0, 0.0, true, t);
    expect(!v.is_rolling_back(), "rolling back while driving forward");
    expect(level_of(v.diagnostics(t), "rolling_back") == DiagnosticStatus::OK, "diag OK");
    int first = -1;
    for (int k = 1; k <= 40 && first < 0; ++k) {
      run_validation(v, 1, -1.0, 0.0, 0.0, 0.0, 0.0, true, t);
      if (v.is_rolling_back()) first = k;
    }
    expect(first == 24, "first rolling back sample " + std::to_string(first));
    expect(level_of(v.diagnostics(t), "rolling_back") == DiagnosticStatus::ERROR, "diag ERROR");
    run_validation(v, 1, -1.0, 0.0, 0.0, 0.0, 0.0, false, t);
    expect(!v.is_rolling_back(), "reset when not autonomous");
    return "ERROR from the " + std::to_string(first) + "th sample at -1 m/s; reset when not autonomous";
  });

  check("validator_yaw", [&] {
    lockstep_runner::ControlValidation v(validator_files, epoch);
    Nanoseconds t = epoch;
    run_validation(v, 1, 5.0, 0.1, 0.0, 0.0, 0.0, true, t);
    const auto ok = level_of(v.diagnostics(t), "yaw_deviation");
    run_validation(v, 1, 5.0, 0.5, 0.0, 0.0, 0.0, true, t);
    const auto warn = level_of(v.diagnostics(t), "yaw_deviation");
    run_validation(v, 1, 5.0, 1.1, 0.0, 0.0, 0.0, true, t);
    const auto error = level_of(v.diagnostics(t), "yaw_deviation");
    expect(ok == DiagnosticStatus::OK && warn == DiagnosticStatus::WARN && error == DiagnosticStatus::ERROR,
      "levels " + std::to_string(ok) + std::to_string(warn) + std::to_string(error));
    return "0.1 rad OK, 0.5 rad WARN, 1.1 rad ERROR";
  });

  check("validator_max_distance", [&] {
    lockstep_runner::ControlValidation v(validator_files, epoch);
    Nanoseconds t = epoch;
    run_validation(v, 1, 5.0, 0.0, 0.0, 0.0, 19.0, true, t);
    expect(v.is_valid_max_distance_deviation(), "19 m invalid");
    run_validation(v, 1, 5.0, 0.0, 0.0, 0.0, 21.0, true, t);
    expect(!v.is_valid_max_distance_deviation(), "21 m valid");
    expect(level_of(v.diagnostics(t), "max_distance_deviation") == DiagnosticStatus::ERROR, "diag");
    return "predicted 19 m off: valid, 21 m off: ERROR (max 20 m)";
  });

  check("validator_acceleration_error", [&] {
    lockstep_runner::ControlValidation v(validator_files, epoch);
    Nanoseconds t = epoch;
    run_validation(v, 5, 5.0, 0.0, 0.0, 0.0, 0.0, true, t);
    expect(v.is_valid_acc(), "invalid at rest");
    int first = -1;
    for (int k = 1; k <= 300 && first < 0; ++k) {
      run_validation(v, 1, 5.0, 0.0, 0.0, 3.0, 0.0, true, t);
      if (!v.is_valid_acc()) first = k;
    }
    expect(first == 14, "first invalid sample " + std::to_string(first));
    expect(level_of(v.diagnostics(t), "acceleration_error") == DiagnosticStatus::ERROR, "diag");
    return "command 3 m/s^2, measured 0: ERROR from the " + std::to_string(first) + "th sample";
  });

  // ---------------------------------------------------------------- MRM
  const auto mrm_config = lockstep_runner::psim_mrm_config(config);
  const auto autonomous_available = [&](lockstep_runner::MrmChain & m, Nanoseconds t) {
    m.update_graph(t);
    return static_cast<bool>(m.availability().autonomous);
  };

  check("mrm_graph_levels", [&] {
    lockstep_runner::MrmChain m(mrm_config);
    Nanoseconds t = epoch;
    const auto leaves = m.graph_struct(t).diags.size();
    if (!autonomous_available(m, t)) {
      const auto st = m.graph_struct(t);
      const auto ss = m.graph_status(t);
      std::string bad;
      for (size_t i = 0; i < ss.nodes.size(); ++i) {
        if (ss.nodes[i].level != 0) bad += " " + st.nodes[i].path + "=" + std::to_string(ss.nodes[i].level);
      }
      for (size_t i = 0; i < ss.diags.size(); ++i) {
        if (ss.diags[i].level != 0) bad += " leaf[" + st.diags[i].name + "]=" + std::to_string(ss.diags[i].level);
      }
      throw std::runtime_error("autonomous not available with every leaf OK; not OK:" + bad);
    }
    expect(!m.availability().comfortable_stop, "comfortable stop available (dp_comfortable_stop_blocked)");
    expect(m.availability().stop, "stop not available");
    std::string result = std::to_string(leaves) + " leaves; all OK: autonomous yes, comfortable_stop no";
    const auto expect_after = [&](const std::string & name, std::uint8_t level, bool available) {
      lockstep_runner::MrmChain c(mrm_config);
      // The graph is the underlay's: a leaf it no longer has (or has disabled, `type: ok`) cannot cause an MRM.
      const auto leaves_here = c.graph_struct(t).diags;
      if (std::none_of(leaves_here.begin(), leaves_here.end(), [&](const auto & d) { return d.name == name; })) {
        result += "; " + name.substr(name.find(": ") + 2) + " (not in this graph)";
        return;
      }
      t += 100 * ms;
      c.report(t, one_diag(t, name, level));
      const bool a = autonomous_available(c, t);
      expect(a == available, name + " level " + std::to_string(level) + ": autonomous " + (a ? "yes" : "no"));
      result += "; " + name.substr(name.find(": ") + 2) + "=" + std::to_string(level) + (a ? " ok" : " MRM");
    };
    using S = DiagnosticStatus;
    expect_after("control_validator: control_validation_rolling_back", S::ERROR, false);
    expect_after("control_validator: control_validation_max_distance_deviation", S::ERROR, false);
    expect_after("control_validator: control_validation_yaw_deviation", S::ERROR, false);
    expect_after("control_validator: control_validation_yaw_deviation", S::WARN, true);
#ifdef LR_CV_BOUNDARY
    expect_after("control_validator: control_validation_uncrossable_bound_departure", S::ERROR, false);
#endif
    expect_after("control_validator: control_validation_acceleration_error", S::ERROR, true);
    expect_after("control_validator: control_validation_latency", S::ERROR, true);
    expect_after("trajectory_selector_node: trajectory_feasibility_filter_high_caution", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_validator_collision_check_filter_emergency", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_validator_collision_check_filter_moderate", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_validator_traffic_light_filter_danger", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_validator_crosswalk_filter_high_caution", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_validator_uncrossable_boundary_departure_danger", S::ERROR, false);
    expect_after("trajectory_selector_node: trajectory_feasibility_filter_high_caution", S::WARN, true);
    return result;
  });

  // A reported leaf that stops being reported goes STALE after 3 s, as in psim.
  check("mrm_graph_stale", [&] {
    lockstep_runner::MrmChain m(mrm_config);
    const auto name = "control_validator: control_validation_rolling_back";
    m.report(epoch, one_diag(epoch, name, DiagnosticStatus::OK));
    expect(autonomous_available(m, epoch + 2900 * ms), "unavailable at 2.9 s");
    expect(!autonomous_available(m, epoch + 3000 * ms), "available at 3.0 s");
    return "OK once, then silent: available at 2.9 s, not at 3.0 s";
  });

  // The emergency stop operator alone: from the gate's last output (0.5 m/s^2, 5 m/s, steering 0.04),
  // jerk -20 to -6 m/s^2, the steering held.
  check("mrm_operator", [&] {
    lockstep_runner::MrmChain m(mrm_config);
    Nanoseconds t = epoch;
    m.report(t, one_diag(t, "control_validator: control_validation_rolling_back", DiagnosticStatus::ERROR));
    m.on_gate_output(command(t, 0.5, 5.0, 0.04));
    m.update_graph(t);
    m.update_handler(t, OperationModeState::AUTONOMOUS, true, 5.0);
    expect(m.mrm_state().state == MrmState::MRM_OPERATING, "state " + std::to_string(m.mrm_state().state));
    expect(m.mrm_state().behavior == MrmState::EMERGENCY_STOP, "behavior");
    expect(m.is_system_emergency() && m.emergency_stop_operating(), "operator not operating");
    m.on_gate_output(command(t, 9.0, 9.0, 0.5));  // ignored while operating
    std::string trace;
    double a = 0.5;
    for (int k = 1; k <= 30; ++k) {
      const Nanoseconds tk = t + k * 33'333'333;
      const auto c = m.update_operator(tk);
      a = std::max(a - 20.0 * 0.033333333, -6.0);
      expect_near(c.longitudinal.acceleration, a, 1e-4, "acc at " + std::to_string(k));
      expect(c.lateral.steering_tire_angle == 0.04f, "steering not held");
      if (k <= 2 || k == 30) trace += num_str(c.longitudinal.acceleration) + " ";
    }
    return "acc " + trace + "(k = 1, 2, 30 at 30 Hz), steering 0.04 held";
  });

  // The chain: rolling back ERROR -> MRM -> operator -> gate -> an ideal ego until it stops, then
  // recovery when the diagnostic is OK again.
  check("mrm_chain_stop_and_recover", [&] {
    lockstep_runner::MrmChain m(mrm_config);
    lockstep_runner::VehicleCmdGate gate(gate_params);
    double v = 5.0, a = 0.0;
    Nanoseconds t = epoch;
    gate.seed(t, v, a, 0.04);
    const auto rolling_back = "control_validator: control_validation_rolling_back";
    std::uint8_t level = DiagnosticStatus::OK;
    Nanoseconds t_mrm = -1, t_stop = -1, t_succeeded = -1, t_normal = -1;
    double min_gate_acc = 0, max_jerk = 0, prev_gate_acc = 0;
    Control emergency;
    // 1 ms ticks: control 30 ms, operator 33.3 ms, aggregator / handler 100 ms.
    for (Nanoseconds k = 0; k <= 20000; ++k) {
      t = epoch + k * ms;
      if (k == 500) level = DiagnosticStatus::ERROR;
      if (t_stop > 0 && t >= t_stop + 2000 * ms) level = DiagnosticStatus::OK;
      if (k % 100 == 0) {
        m.report(t, one_diag(t, rolling_back, level));
        m.update_graph(t);
        m.update_handler(t, OperationModeState::AUTONOMOUS, true, v);
        if (t_mrm < 0 && m.is_system_emergency()) t_mrm = t;
        if (t_succeeded < 0 && m.mrm_state().state == MrmState::MRM_SUCCEEDED) t_succeeded = t;
        if (t_succeeded > 0 && t_normal < 0 && m.mrm_state().state == MrmState::NORMAL) t_normal = t;
      }
      if (k > 0 && (k * 3) / 100 != ((k - 1) * 3) / 100) emergency = m.update_operator(t);  // 30 Hz
      if (k % 30 == 0) {
        lockstep_runner::GateInputs in;
        in.command = command(t, 0.5, 5.0, 0.04);  // the controller keeps asking to drive on
        in.velocity = v;
        in.acceleration = a;
        in.steering = 0.04;
        in.system_emergency = m.is_system_emergency();
        in.emergency_command = emergency;
        const auto out = gate.filter(t, in);
        m.on_gate_output(out);
        if (in.system_emergency) {
          min_gate_acc = std::min(min_gate_acc, static_cast<double>(out.longitudinal.acceleration));
          max_jerk = std::max(max_jerk, std::abs(out.longitudinal.acceleration - prev_gate_acc) / 0.03);
          expect(std::abs(out.lateral.steering_tire_angle - 0.04f) < 1e-6, "steering changed in MRM");
        }
        prev_gate_acc = out.longitudinal.acceleration;
        a = out.longitudinal.acceleration;
      }
      v = std::max(0.0, v + a * 1e-3);  // ideal ego: the commanded acceleration, no reversing
      if (t_mrm > 0 && t_stop < 0 && v < 0.001) t_stop = t;
    }
    expect(t_mrm > 0 && t_stop > 0 && t_succeeded > 0 && t_normal > 0, "a phase is missing");
    expect_near(min_gate_acc, -5.0, 1e-5, "gate acceleration in MRM");
    expect(max_jerk <= 5.0 + 1e-3, "jerk above 5 m/s^3 in MRM: " + num_str(max_jerk));
    expect(!m.is_system_emergency() && !m.emergency_stop_operating(), "MRM not cleared");
    std::ostringstream s;
    s << "ERROR at 0.5 s -> MRM at " << (t_mrm - epoch) * 1e-9 << " s, gate min acc " << min_gate_acc
      << " (operator -6), max |jerk| " << max_jerk << " in MRM, stopped at "
      << (t_stop - epoch) * 1e-9 << " s, MRM_SUCCEEDED at " << (t_succeeded - epoch) * 1e-9
      << " s, OK again 2 s later -> NORMAL at " << (t_normal - epoch) * 1e-9 << " s";
    return s.str();
  });

  // ---------------------------------------------------------------- MPC predicted trajectory tap
  const std::vector<std::string> controller_files{
    config + "/control/common/nearest_search.param.yaml",
    config + "/control/trajectory_follower/trajectory_follower_node.param.yaml",
    config + "/control/trajectory_follower/longitudinal/pid.param.yaml",
    config + "/control/trajectory_follower/lateral/mpc.param.yaml", options.vehicle_info};
  const auto tap_check = [&](bool intra_process) {
    const auto node = lockstep_runner::make_component_node(
      intra_process ? "controller" : "controller_dds", controller_files, epoch, intra_process);
    node->declare_parameter<double>("ctrl_period");
    node->declare_parameter<std::string>("trajectory_reference_mode", "spatial");
    // The MPC and the PID controller on the same node, as the runner's TrajectoryFollower holds both: the
    // intra-process node must accept every publisher both create.
    lockstep_runner::compat::ControlPair controllers(*node);
    lockstep_runner::PredictedTrajectoryTap tap(*node);
    expect(tap.intra_process() == intra_process, "mode");
    autoware::motion::control::trajectory_follower::InputData input;
    input.current_trajectory = straight(epoch, 0.0, 0.0, 5.0, 80);
#ifdef LR_CTRL_TRAJECTORY_RECEIVED_AT
    input.trajectory_received_at = rclcpp::Time(epoch, RCL_ROS_TIME);
#endif
    input.current_odometry = odometry(epoch, 1.0, 0.0, 0.0, 5.0);
    input.current_steering.stamp = stamp(epoch);
    input.current_accel = accel(epoch, 0.0);
    input.current_operation_mode.mode = OperationModeState::AUTONOMOUS;
    input.current_operation_mode.is_autoware_control_enabled = true;
    std::string result;
    int taken = 0;
    for (int k = 0; k < 3; ++k) {
      const Nanoseconds t = epoch + k * control_period;
      lockstep_runner::set_component_node_time(*node, t);
      input.current_odometry = odometry(t, 1.0 + 5.0 * 0.03 * k, 0.0, 0.0, 5.0);
      // The check is the MPC's predicted trajectory: the PID controller may still be waiting for its inputs.
      std::string why;
      const auto outputs = controllers.run(input, node->now(), &why);
      expect(outputs || why.rfind("longitudinal", 0) == 0, "MPC not ready: " + why);
      const auto predicted = tap.take(t);
      if (predicted) {
        ++taken;
        if (k == 0) {
          result = std::to_string(predicted->points.size()) + " points, last x " +
                   num_str(predicted->points.empty() ? 0.0 : predicted->points.back().pose.position.x);
        }
      }
      expect(!tap.take(t), "a second message in the same cycle");
    }
    expect(taken == 3, "taken " + std::to_string(taken) + " of 3 cycles");
    return result + ", stamp = the controller's time, every cycle";
  };
  check("tap_intra_process", [&] { return tap_check(true); });
  check("tap_dds", [&] { return tap_check(false); });

  std::printf("RESULT: %d check(s) failed\n", failures);
  rclcpp::shutdown();
  return failures;
}
