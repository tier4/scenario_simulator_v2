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

// ControlValidation (control.hpp) fed with a psim run's own inputs, compared with what psim's
// control_validator published. The bag is read in log-time order; the messages the node polls
// (kinematics, acceleration, predicted and reference trajectories, operation mode) are held as the
// latest received, the map comes from /map/vector_map (lanelet2_utils::from_autoware_map_msgs, as the
// node deserializes it), and each /control/command/control_cmd runs one validation at its log time
// (psim's Autoware runs on the wall clock, the bag's axis). Each psim validation_status is paired with
// the validation nearest to its stamp.
//
//   lockstep_control_replay --bag <rosbag2 dir> --config <autoware_launch config> \
//     --vehicle-info <vehicle_info.param.yaml> [--mode validator|gate|controller] [--csv <out.csv>]
//     [--predicted-offset <m>] [--now output|input|stamp|stamp-mono] [--pause psim|ours]
//     [--input-time log|stamp|robust] [--input-shift-ms <ms>] [--trajectory-shift-ms <ms>] [--construct-at first|origin]
//
// --mode gate: VehicleCmdGate. Each psim gate output (/control/command/control_cmd) is reproduced from
// the input command with the same stamp (the controller's, or the emergency stop operator's during an
// MRM), at the output's log time (--now output, the default), the input's (--now input) or the input's
// stamp (--now stamp: the recorder can receive late and in bursts, the stamp cannot; --now stamp-mono:
// the stamp, never before the previous call, since the two streams' stamps interleave), with the
// operation mode, engage, MRM state, kinematics, acceleration and steering received by then. The
// outputs and /control/vehicle_cmd_gate/is_filter_activated (k-th with k-th) are compared. The AD API
// pause is psim's /control/vehicle_cmd_gate/is_paused (--pause psim, the default) or MotionPause's
// (--pause ours); MotionPause runs alongside either way and its pause changes are listed.
//
// --mode controller: the MPC and PID controllers built as the runner builds them (one node holding the
// trajectory follower's five parameter files, never spun) and run at the stamp of each psim
// /control/trajectory_follower/control_cmd (the node's timer time), with the latest inputs received
// by then (--input-time log: their log time, the default; stamp: their header stamp; --input-shift-ms
// moves the log times earlier, --trajectory-shift-ms only the trajectory's; robust: the log time unless the recorder stalled, else stamp plus the
// topic's usual delay, see estimate_arrival). The command and the predicted trajectory (psim's first at
// or after the stamp) are compared. --construct-at origin builds the node at the bag's start instead of just
// before the first run (the PID's m_last_running_time starts at its construction time). --input-time robust also applies to the gate's inputs.
//
// --predicted-offset shifts every predicted trajectory point to its left by that many metres: with
// the real map, it shows the boundary departure check firing.

#include "lockstep_runner/control.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware/mpc_lateral_controller/mpc_lateral_controller.hpp>
#include <autoware/pid_longitudinal_controller/pid_longitudinal_controller.hpp>
#include <autoware/trajectory_follower_base/input_data.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>

#include "lockstep_runner/ros_compat.hpp"
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_vehicle_msgs/msg/engage.hpp>
#include <tier4_control_msgs/msg/is_paused.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace
{
using lockstep_runner::Nanoseconds;

// rosbag2_storage::SerializedBagMessage::time_stamp (Humble) is recv_timestamp from Jazzy on, as in
// recorded_objects.cpp.
template <typename T, typename = void>
struct has_recv_timestamp : std::false_type
{
};
template <typename T>
struct has_recv_timestamp<T, std::void_t<decltype(std::declval<T>().recv_timestamp)>>
: std::true_type
{
};
template <typename T>
Nanoseconds log_time(const T & message)
{
  if constexpr (has_recv_timestamp<T>::value) {
    return message.recv_timestamp;
  } else {
    return message.time_stamp;
  }
}
using Status = autoware_control_validator::msg::ControlValidatorStatus;
using autoware_adapi_v1_msgs::msg::OperationModeState;

template <typename T>
T deserialize(const rosbag2_storage::SerializedBagMessage & m)
{
  static rclcpp::Serialization<T> serialization;
  rclcpp::SerializedMessage serialized(*m.serialized_data);
  T message;
  serialization.deserialize_message(&serialized, &message);
  return message;
}

Nanoseconds ns(const builtin_interfaces::msg::Time & t) { return rclcpp::Time(t).nanoseconds(); }

struct Flag
{
  const char * name;
  std::function<bool(const Status &)> get;
};

const std::vector<Flag> flags{
  {"is_valid_max_distance_deviation", [](const Status & s) { return s.is_valid_max_distance_deviation; }},
  {"is_valid_acc", [](const Status & s) { return s.is_valid_acc; }},
  {"is_rolling_back", [](const Status & s) { return s.is_rolling_back; }},
  {"is_over_velocity", [](const Status & s) { return s.is_over_velocity; }},
  {"is_valid_lateral_jerk", [](const Status & s) { return s.is_valid_lateral_jerk; }},
  {"has_overrun_stop_point", [](const Status & s) { return s.has_overrun_stop_point; }},
  {"will_overrun_stop_point", [](const Status & s) { return s.will_overrun_stop_point; }},
  {"is_valid_latency", [](const Status & s) { return s.is_valid_latency; }},
  {"is_valid_yaw", [](const Status & s) { return s.is_valid_yaw; }},
  {"is_warn_yaw", [](const Status & s) { return s.is_warn_yaw; }},
  {"will_cross_uncrossable_bound", [](const Status & s) { return s.will_cross_uncrossable_bound; }},
};

struct Value
{
  const char * name;
  std::function<double(const Status &)> get;
};

const std::vector<Value> values{
  {"max_distance_deviation", [](const Status & s) { return s.max_distance_deviation; }},
  {"yaw_deviation", [](const Status & s) { return s.yaw_deviation; }},
  {"vehicle_vel", [](const Status & s) { return s.vehicle_vel; }},
  {"target_vel", [](const Status & s) { return s.target_vel; }},
  {"desired_acc", [](const Status & s) { return s.desired_acc; }},
  {"measured_acc", [](const Status & s) { return s.measured_acc; }},
  {"lateral_jerk", [](const Status & s) { return s.lateral_jerk; }},
  {"dist_to_stop", [](const Status & s) { return s.dist_to_stop; }},
  {"latency", [](const Status & s) { return s.latency; }},
};
}  // namespace

namespace
{
using lockstep_runner::Control;
using lockstep_runner::Trajectory;
using autoware_vehicle_msgs::msg::SteeringReport;

struct BagMessage
{
  Nanoseconds log;
  std::string topic;
  std::shared_ptr<rosbag2_storage::SerializedBagMessage> message;
};

std::vector<BagMessage> read_all(const std::string & bag, const std::vector<std::string> & topics)
{
  rosbag2_cpp::Reader reader;
  reader.open(bag);
  rosbag2_storage::StorageFilter filter;
  filter.topics = topics;
  reader.set_filter(filter);
  std::vector<BagMessage> out;
  while (reader.has_next()) {
    auto m = reader.read_next();
    out.push_back({log_time(*m), m->topic_name, m});
  }
  return out;
}

// The stamp a message carries (header.stamp or stamp), for the topics read here.
Nanoseconds stamp_of(const BagMessage & m);

// When a node received each message, estimated: the recorder's log time, unless the recorder stalled
// (it does, for up to 1.5 s, and then writes a burst). A message whose log - stamp exceeds its topic's
// 90th percentile by more than 5 ms is taken as stalled, and gets its stamp plus the topic's median
// delay instead. Topics are those listed; others keep the log time.
void estimate_arrival(std::vector<BagMessage> & messages, const std::set<std::string> & topics)
{
  std::map<std::string, std::vector<Nanoseconds>> delays;
  for (const auto & m : messages) {
    if (topics.count(m.topic)) delays[m.topic].push_back(m.log - stamp_of(m));
  }
  std::map<std::string, std::pair<Nanoseconds, Nanoseconds>> usual;  // median, stall threshold
  for (auto & [topic, d] : delays) {
    std::sort(d.begin(), d.end());
    usual[topic] = {d[d.size() / 2], d[d.size() * 9 / 10] + 5'000'000};
  }
  std::map<std::string, int> stalled;
  for (auto & m : messages) {
    const auto it = usual.find(m.topic);
    if (it == usual.end()) continue;
    const auto stamp = stamp_of(m);
    if (m.log - stamp > it->second.second) {
      m.log = stamp + it->second.first;
      ++stalled[m.topic];
    }
  }
  for (const auto & [topic, u] : usual) {
    std::printf("  arrival of %s: median delay %.2f ms, stalled above %.2f ms: %d of %zu re-timed\n", topic.c_str(),
      static_cast<double>(u.first) * 1e-6, static_cast<double>(u.second) * 1e-6, stalled[topic], delays[topic].size());
  }
  std::stable_sort(messages.begin(), messages.end(), [](const BagMessage & a, const BagMessage & b) { return a.log < b.log; });
}

// The largest |psim - ours| of a value, where, and how many exceed a tolerance.
struct Diff
{
  std::string name;
  double tolerance;
  double max{0}, at{0};
  int over{0}, n{0};
  void add(double t, double psim, double ours)
  {
    const double d = std::abs(psim - ours);
    ++n;
    if (d > tolerance) ++over;
    if (d > max) { max = d; at = t; }
  }
  void print() const
  {
    std::printf("  %-28s max |psim - ours| %-12.6g at %8.3f s, over %g: %d of %d\n", name.c_str(), max, at,
      tolerance, over, n);
  }
};

const std::string t_raw = "/control/trajectory_follower/control_cmd", t_em = "/system/emergency/control_cmd",
                  t_gate = "/control/command/control_cmd", t_act = "/control/vehicle_cmd_gate/is_filter_activated",
                  t_kin2 = "/localization/kinematic_state", t_acc2 = "/localization/acceleration",
                  t_steer = "/vehicle/status/steering_status", t_opm = "/system/operation_mode/state",
                  t_engage = "/autoware/engage", t_mrm = "/system/fail_safe/mrm_state", t_traj = "/planning/trajectory",
                  t_pred2 = "/control/trajectory_follower/lateral/predicted_trajectory",
                  t_paused = "/control/vehicle_cmd_gate/is_paused";

Nanoseconds stamp_of(const BagMessage & m)
{
  const auto & t = m.topic;
  if (t == t_raw || t == t_em || t == t_gate) return ns(deserialize<Control>(*m.message).stamp);
  if (t == t_kin2) return ns(deserialize<nav_msgs::msg::Odometry>(*m.message).header.stamp);
  if (t == t_acc2) return ns(deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m.message).header.stamp);
  if (t == t_steer) return ns(deserialize<SteeringReport>(*m.message).stamp);
  if (t == t_opm) return ns(deserialize<OperationModeState>(*m.message).stamp);
  if (t == t_engage) return ns(deserialize<autoware_vehicle_msgs::msg::Engage>(*m.message).stamp);
  if (t == t_mrm) return ns(deserialize<lockstep_runner::MrmState>(*m.message).stamp);
  if (t == t_traj || t == t_pred2) return ns(deserialize<Trajectory>(*m.message).header.stamp);
  if (t == t_paused) return ns(deserialize<tier4_control_msgs::msg::IsPaused>(*m.message).stamp);
  return m.log;
}

int gate_mode(
  const std::string & bag, const std::string & config, const std::string & vehicle_info, const std::string & csv,
  const std::string & now_from, bool our_pause, bool robust_arrival)
{
  auto messages =
    read_all(bag, {t_raw, t_em, t_gate, t_act, t_kin2, t_acc2, t_steer, t_opm, t_engage, t_mrm, t_paused});
  if (messages.empty()) return 1;
  // The gate publishes is_paused at the end of the call whose output already used the new state:
  // apply a change 1 ms before its log time, i.e. before that output.
  for (auto & m : messages) {
    if (m.topic == t_paused) m.log -= 1'000'000;
  }
  std::stable_sort(messages.begin(), messages.end(), [](const BagMessage & a, const BagMessage & b) { return a.log < b.log; });
  const Nanoseconds bag_origin = messages.front().log;
  if (robust_arrival) {
    estimate_arrival(messages, {t_kin2, t_acc2, t_steer, t_opm, t_engage, t_mrm, t_em, t_raw});
    // The gate handles its output's input when it arrives: order the outputs by that time too.
    std::map<Nanoseconds, Nanoseconds> arrival_by_stamp;
    for (const auto & m : messages) {
      if (m.topic == t_raw || m.topic == t_em) arrival_by_stamp.emplace(stamp_of(m), m.log);
    }
    for (auto & m : messages) {
      if (m.topic == t_gate) {
        const auto it = arrival_by_stamp.find(stamp_of(m));
        if (it != arrival_by_stamp.end()) m.log = it->second + 1;  // just after its input
      }
    }
    std::stable_sort(messages.begin(), messages.end(), [](const BagMessage & a, const BagMessage & b) { return a.log < b.log; });
  }
  const Nanoseconds origin = bag_origin;
  std::map<Nanoseconds, std::pair<Nanoseconds, Control>> auto_by_stamp, emergency_by_stamp;
  for (const auto & m : messages) {
    if (m.topic == t_raw || m.topic == t_em) {
      const auto c = deserialize<Control>(*m.message);
      (m.topic == t_raw ? auto_by_stamp : emergency_by_stamp)[ns(c.stamp)] = {m.log, c};
    }
  }

  lockstep_runner::VehicleCmdGate gate(lockstep_runner::read_gate_params(
    config + "/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml", vehicle_info));
  lockstep_runner::GateInputs in;
  // The node's defaults before its subscriptions get anything.
  in.engaged = false;
  in.in_transition = false;
  in.autoware_control_enabled = false;
  in.system_emergency = false;
  struct Row { double t; bool emergency_input; Control psim, ours; lockstep_runner::IsFilterActivated act; };
  std::vector<Row> rows;
  std::vector<lockstep_runner::IsFilterActivated> psim_act;
  int unmatched = 0;
  lockstep_runner::MotionPause motion;
  Nanoseconds next_motion_tick = origin, last_now = 0;
  bool psim_paused = false, ours_paused_prev = false;
  std::vector<std::pair<double, bool>> psim_pause_changes, our_pause_changes;
  for (const auto & m : messages) {
    const auto & topic = m.topic;
    const double t_now = static_cast<double>(m.log - origin) * 1e-9;
    if (topic == t_paused) {
      psim_paused = deserialize<tier4_control_msgs::msg::IsPaused>(*m.message).data;
      psim_pause_changes.emplace_back(t_now, psim_paused);
    } else if (topic == t_kin2) {
      const auto odometry = deserialize<nav_msgs::msg::Odometry>(*m.message);
      in.velocity = odometry.twist.twist.linear.x;
      const auto & v = odometry.twist.twist.linear;
      motion.observe(m.log, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
      // MotionNode's 10 Hz timer, ticking on the bag's 100 ms grid.
      while (next_motion_tick <= m.log) {
        const bool p = motion.on_timer(next_motion_tick);
        if (p != ours_paused_prev) {
          our_pause_changes.emplace_back(static_cast<double>(next_motion_tick - origin) * 1e-9, p);
          ours_paused_prev = p;
        }
        next_motion_tick += 100'000'000;
      }
    } else if (topic == t_acc2) {
      in.acceleration = deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m.message).accel.accel.linear.x;
    } else if (topic == t_steer) {
      in.steering = deserialize<SteeringReport>(*m.message).steering_tire_angle;
    } else if (topic == t_opm) {
      const auto mode = deserialize<OperationModeState>(*m.message);
      in.in_transition = mode.is_in_transition;
      in.autoware_control_enabled = mode.is_autoware_control_enabled;
    } else if (topic == t_engage) {
      in.engaged = deserialize<autoware_vehicle_msgs::msg::Engage>(*m.message).engage;
    } else if (topic == t_mrm) {
      const auto s = deserialize<lockstep_runner::MrmState>(*m.message);
      in.system_emergency =
        (s.state == lockstep_runner::MrmState::MRM_OPERATING || s.state == lockstep_runner::MrmState::MRM_SUCCEEDED ||
         s.state == lockstep_runner::MrmState::MRM_FAILED) &&
        s.behavior == lockstep_runner::MrmState::EMERGENCY_STOP;
    } else if (topic == t_em) {
      in.emergency_command = deserialize<Control>(*m.message);
    } else if (topic == t_act) {
      psim_act.push_back(deserialize<lockstep_runner::IsFilterActivated>(*m.message));
    } else if (topic == t_gate) {
      const auto psim = deserialize<Control>(*m.message);
      const auto stamp = ns(psim.stamp);
      const auto * source = &auto_by_stamp;
      auto it = auto_by_stamp.find(stamp);
      if (it == auto_by_stamp.end()) {
        source = &emergency_by_stamp;
        it = emergency_by_stamp.find(stamp);
        if (it == emergency_by_stamp.end()) { ++unmatched; continue; }
      }
      in.command = it->second.second;
      // The gate's now: the output's log time, the input's log time, or the input's stamp (the time the
      // controller or the operator made it; the gate runs within a millisecond of it).
      Nanoseconds now = now_from == "output" ? m.log : now_from == "input" ? it->second.first : stamp;
      // stamp-mono: the stamp, but never before the previous call (the controller's and the operator's
      // stamps come from two publishers and interleave out of order; the gate's clock does not).
      if (now_from == "stamp-mono") now = std::max(now, last_now);
      last_now = now;
      in.paused = our_pause ? motion.paused() : psim_paused;
      const auto ours = gate.filter(now, in);
      const bool p = motion.on_start_requested(now, gate.is_start_requested());
      if (p != ours_paused_prev) {
        our_pause_changes.emplace_back(t_now, p);
        ours_paused_prev = p;
      }
      rows.push_back({static_cast<double>(m.log - origin) * 1e-9, source == &emergency_by_stamp, psim, ours,
        gate.is_filter_activated()});
    }
  }
  std::printf("gate outputs: psim %zu reproduced (%d without a matching input), from emergency commands %ld; "
              "is_filter_activated: psim %zu\n", rows.size(), unmatched,
    std::count_if(rows.begin(), rows.end(), [](const Row & r) { return r.emergency_input; }), psim_act.size());
  for (const bool emergency : {false, true}) {
    std::vector<Diff> d{{"longitudinal.acceleration", 1e-4}, {"longitudinal.velocity", 1e-4},
      {"longitudinal.jerk", 1e-4}, {"lateral.steering_tire_angle", 1e-5}, {"lateral.steering_rate", 1e-5}};
    for (const auto & r : rows) {
      if (r.psim.longitudinal.velocity != r.psim.longitudinal.velocity) continue;
      const bool in_emergency = r.emergency_input || r.psim.longitudinal.acceleration < -4.9;
      if (in_emergency != emergency) continue;
      d[0].add(r.t, r.psim.longitudinal.acceleration, r.ours.longitudinal.acceleration);
      d[1].add(r.t, r.psim.longitudinal.velocity, r.ours.longitudinal.velocity);
      d[2].add(r.t, r.psim.longitudinal.jerk, r.ours.longitudinal.jerk);
      d[3].add(r.t, r.psim.lateral.steering_tire_angle, r.ours.lateral.steering_tire_angle);
      d[4].add(r.t, r.psim.lateral.steering_tire_rotation_rate, r.ours.lateral.steering_tire_rotation_rate);
    }
    std::printf(emergency ? "outputs in an emergency stop (emergency input, or at the -5 limit):\n"
                          : "outputs from the controller's commands:\n");
    for (const auto & x : d) x.print();
  }
  // is_filter_activated: one per filter call, in the same order as the outputs.
  int act_mismatch = 0, act_true_psim = 0, act_true_ours = 0;
  double first_mismatch = -1;
  const size_t n = std::min(psim_act.size(), rows.size());
  for (size_t k = 0; k < n; ++k) {
    const auto & a = psim_act[k];
    const auto & b = rows[k].act;
    act_true_psim += a.is_activated;
    act_true_ours += b.is_activated;
    if (a.is_activated != b.is_activated || a.is_activated_on_acceleration != b.is_activated_on_acceleration ||
        a.is_activated_on_steering != b.is_activated_on_steering || a.is_activated_on_jerk != b.is_activated_on_jerk ||
        a.is_activated_on_speed != b.is_activated_on_speed ||
        a.is_activated_on_steering_rate != b.is_activated_on_steering_rate) {
      ++act_mismatch;
      if (first_mismatch < 0) first_mismatch = rows[k].t;
    }
  }
  const auto show = [](const char * who, const std::vector<std::pair<double, bool>> & c) {
    std::printf("pause changes (%s):", who);
    for (const auto & [t, p] : c) std::printf(" %.3f %s", t, p ? "pause" : "resume");
    std::printf("\n");
  };
  show("psim /control/vehicle_cmd_gate/is_paused", psim_pause_changes);
  show(our_pause ? "MotionPause, fed to the gate" : "MotionPause, alongside (the gate takes psim's)", our_pause_changes);
  std::printf("is_filter_activated: %zu compared, activated psim %d / ours %d, any flag differs %d (first at %.3f s)\n",
    n, act_true_psim, act_true_ours, act_mismatch, first_mismatch);
  if (!csv.empty()) {
    std::ofstream out(csv);
    out << "t,emergency_input,psim_acc,ours_acc,psim_vel,ours_vel,psim_steer,ours_steer,psim_act,ours_act\n";
    for (size_t k = 0; k < rows.size(); ++k) {
      const auto & r = rows[k];
      out << r.t << "," << r.emergency_input << "," << r.psim.longitudinal.acceleration << ","
          << r.ours.longitudinal.acceleration << "," << r.psim.longitudinal.velocity << ","
          << r.ours.longitudinal.velocity << "," << r.psim.lateral.steering_tire_angle << ","
          << r.ours.lateral.steering_tire_angle << "," << (k < psim_act.size() ? psim_act[k].is_activated : -1)
          << "," << r.act.is_activated << "\n";
    }
  }
  return 0;
}

int controller_mode(
  const std::string & bag, const std::string & config, const std::string & vehicle_info, const std::string & csv,
  bool input_by_stamp, Nanoseconds input_shift, bool robust_arrival, Nanoseconds trajectory_shift, bool construct_at_origin)
{
  auto messages = read_all(bag, {t_raw, t_pred2, t_traj, t_kin2, t_acc2, t_steer, t_opm});
  if (messages.empty()) return 1;
  const Nanoseconds origin = messages.front().log;
  if (robust_arrival) estimate_arrival(messages, {t_traj, t_kin2, t_acc2, t_steer, t_opm});
  struct Input { Nanoseconds key; const BagMessage * m; };
  std::vector<Input> inputs;
  std::vector<std::pair<Nanoseconds, Control>> outputs;  // psim, by their stamp (the timer time)
  std::map<Nanoseconds, Trajectory> predicted_by_stamp;
  for (const auto & m : messages) {
    if (m.topic == t_raw) {
      const auto c = deserialize<Control>(*m.message);
      outputs.emplace_back(ns(c.stamp), c);
    } else if (m.topic == t_pred2) {
      const auto p = deserialize<Trajectory>(*m.message);
      predicted_by_stamp[ns(p.header.stamp)] = p;
    } else {
      Nanoseconds key = m.log - input_shift - (m.topic == t_traj ? trajectory_shift : 0);
      if (input_by_stamp) {
        if (m.topic == t_traj) key = ns(deserialize<Trajectory>(*m.message).header.stamp);
        else if (m.topic == t_kin2) key = ns(deserialize<nav_msgs::msg::Odometry>(*m.message).header.stamp);
        else if (m.topic == t_acc2) key = ns(deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m.message).header.stamp);
        else if (m.topic == t_steer) key = ns(deserialize<SteeringReport>(*m.message).stamp);
      }
      inputs.push_back({key, &m});
    }
  }
  std::stable_sort(inputs.begin(), inputs.end(), [](const Input & a, const Input & b) { return a.key < b.key; });
  std::sort(outputs.begin(), outputs.end(), [](const auto & a, const auto & b) { return a.first < b.first; });

  // The runner's TrajectoryFollower, on an intra-process node for the predicted trajectory tap.
  const std::string control_dir = config + "/control";
  const auto node = lockstep_runner::make_component_node(
    "controller",
    {control_dir + "/common/nearest_search.param.yaml",
     control_dir + "/trajectory_follower/trajectory_follower_node.param.yaml",
     control_dir + "/trajectory_follower/longitudinal/pid.param.yaml",
     control_dir + "/trajectory_follower/lateral/mpc.param.yaml", vehicle_info},
    (outputs.empty() || construct_at_origin) ? origin : outputs.front().first, true);
  node->declare_parameter<double>("ctrl_period");
  node->declare_parameter<std::string>("trajectory_reference_mode", "spatial");
  const auto diagnostics = lockstep_runner::compat::make_updater(*node);
  namespace tf = autoware::motion::control::trajectory_follower;
  std::shared_ptr<tf::LateralControllerBase> lateral =
    std::make_shared<autoware::motion::control::mpc_lateral_controller::MpcLateralController>(lockstep_runner::compat::for_control(*node), diagnostics);
  std::shared_ptr<tf::LongitudinalControllerBase> longitudinal =
    std::make_shared<autoware::motion::control::pid_longitudinal_controller::PidLongitudinalController>(
      lockstep_runner::compat::for_control(*node), diagnostics);
  lockstep_runner::PredictedTrajectoryTap tap(*node);

  tf::InputData input;
  bool have[5] = {false, false, false, false, false};  // trajectory, odometry, steering, accel, mode
  bool new_trajectory = false;
  size_t next = 0;
  std::vector<Diff> d{{"longitudinal.acceleration", 1e-4}, {"longitudinal.velocity", 1e-4},
    {"lateral.steering_tire_angle", 1e-5}, {"lateral.steering_rate", 1e-5}};
  Diff predicted_xy{"predicted trajectory xy [m]", 1e-3};
  int not_ready = 0, size_differs = 0, no_psim_predicted = 0;
  std::ofstream out;
  if (!csv.empty()) {
    out.open(csv);
    out << "t,psim_acc,ours_acc,psim_vel,ours_vel,psim_steer,ours_steer,pred_n_psim,pred_n_ours,pred_max_xy\n";
  }
  for (const auto & [stamp, psim] : outputs) {
    while (next < inputs.size() && inputs[next].key <= stamp) {
      const auto & m = *inputs[next++].m;
      if (m.topic == t_traj) { input.current_trajectory = deserialize<Trajectory>(*m.message); have[0] = true; new_trajectory = true; }
      else if (m.topic == t_kin2) { input.current_odometry = deserialize<nav_msgs::msg::Odometry>(*m.message); have[1] = true; }
      else if (m.topic == t_steer) { input.current_steering = deserialize<SteeringReport>(*m.message); have[2] = true; }
      else if (m.topic == t_acc2) { input.current_accel = deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m.message); have[3] = true; }
      else if (m.topic == t_opm) { input.current_operation_mode = deserialize<OperationModeState>(*m.message); have[4] = true; }
    }
    lockstep_runner::set_component_node_time(*node, stamp);
    // Controller::processData: the trajectory is stamped as received when a new message is taken.
    if (new_trajectory) {
      input.trajectory_received_at = rclcpp::Time(stamp, RCL_ROS_TIME);
      new_trajectory = false;
    }
    if (!(have[0] && have[1] && have[2] && have[3] && have[4]) || !lateral->isReady(input) ||
        !longitudinal->isReady(input)) {
      ++not_ready;
      continue;
    }
    const auto lat = lateral->run(input);
    const auto lon = longitudinal->run(input);
    longitudinal->sync(lat.sync_data);
    lateral->sync(lon.sync_data);
    const double t = static_cast<double>(stamp - origin) * 1e-9;
    d[0].add(t, psim.longitudinal.acceleration, lon.control_cmd.acceleration);
    d[1].add(t, psim.longitudinal.velocity, lon.control_cmd.velocity);
    d[2].add(t, psim.lateral.steering_tire_angle, lat.control_cmd.steering_tire_angle);
    d[3].add(t, psim.lateral.steering_tire_rotation_rate, lat.control_cmd.steering_tire_rotation_rate);
    const auto ours_predicted = tap.take(stamp);
    // MPC stamps the predicted trajectory when it publishes it, after the timer's now: take psim's
    // first one at or after the stamp, within 30 ms.
    const auto it = predicted_by_stamp.lower_bound(stamp);
    double max_xy = -1;
    size_t n_psim = 0, n_ours = ours_predicted ? ours_predicted->points.size() : 0;
    if (it == predicted_by_stamp.end() || it->first - stamp > 30'000'000) {
      ++no_psim_predicted;
    } else {
      n_psim = it->second.points.size();
      if (n_psim != n_ours) ++size_differs;
      max_xy = 0;
      for (size_t k = 0; k < std::min(n_psim, n_ours); ++k) {
        const auto & a = it->second.points[k].pose.position;
        const auto & b = ours_predicted->points[k].pose.position;
        max_xy = std::max(max_xy, std::hypot(a.x - b.x, a.y - b.y));
      }
      predicted_xy.add(t, max_xy, 0.0);
    }
    if (out) {
      out << t << "," << psim.longitudinal.acceleration << "," << lon.control_cmd.acceleration << ","
          << psim.longitudinal.velocity << "," << lon.control_cmd.velocity << "," << psim.lateral.steering_tire_angle
          << "," << lat.control_cmd.steering_tire_angle << "," << n_psim << "," << n_ours << "," << max_xy << "\n";
    }
  }
  std::printf("controller: psim outputs %zu, ours run %zu (not ready %d); predicted: no psim message at the stamp %d, "
              "point count differs %d\n", outputs.size(), outputs.size() - not_ready, not_ready, no_psim_predicted,
    size_differs);
  for (const auto & x : d) x.print();
  predicted_xy.print();
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string bag, config, vehicle_info, csv;
  double predicted_offset = 0.0;
  std::string mode = "validator", now_at = "output", input_time = "log", pause = "psim";
  double input_shift_ms = 0.0, trajectory_shift_ms = 0.0;
  bool construct_at_origin = false;
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--bag") bag = argv[++i];
    else if (a == "--config") config = argv[++i];
    else if (a == "--vehicle-info") vehicle_info = argv[++i];
    else if (a == "--csv") csv = argv[++i];
    else if (a == "--predicted-offset") predicted_offset = std::stod(argv[++i]);
    else if (a == "--mode") mode = argv[++i];
    else if (a == "--now") now_at = argv[++i];
    else if (a == "--input-time") input_time = argv[++i];
    else if (a == "--pause") pause = argv[++i];
    else if (a == "--input-shift-ms") input_shift_ms = std::stod(argv[++i]);
    else if (a == "--trajectory-shift-ms") trajectory_shift_ms = std::stod(argv[++i]);
    else if (a == "--construct-at") construct_at_origin = std::string(argv[++i]) == "origin";
  }
  if (bag.empty() || config.empty() || vehicle_info.empty()) {
    std::fprintf(stderr, "usage: lockstep_control_replay --bag <dir> --config <dir> --vehicle-info <file>\n");
    return 2;
  }
  rclcpp::init(1, argv);
  if (mode == "gate" || mode == "controller") {
    const int code = mode == "gate" ? gate_mode(bag, config, vehicle_info, csv, now_at, pause == "ours", input_time == "robust")
                                    : controller_mode(bag, config, vehicle_info, csv, input_time == "stamp",
                                        static_cast<Nanoseconds>(input_shift_ms * 1e6), input_time == "robust",
                                        static_cast<Nanoseconds>(trajectory_shift_ms * 1e6), construct_at_origin);
    rclcpp::shutdown();
    return code;
  }

  const std::string t_cmd = "/control/command/control_cmd", t_kin = "/localization/kinematic_state",
                    t_acc = "/localization/acceleration",
                    t_pred = "/control/trajectory_follower/lateral/predicted_trajectory",
                    t_ref = "/planning/trajectory", t_mode = "/api/operation_mode/state", t_map = "/map/vector_map",
                    t_status = "/control/control_validator/validation_status", t_diag = "/diagnostics";

  rosbag2_cpp::Reader reader;
  reader.open(bag);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {t_cmd, t_kin, t_acc, t_pred, t_ref, t_mode, t_map, t_status, t_diag};
  reader.set_filter(filter);

  std::optional<Nanoseconds> origin;
  std::optional<lockstep_runner::ControlValidation> validation;
  lockstep_runner::ControlValidationInputs in;
  bool have_kin = false, have_acc = false;
  bool autonomous = false;  // the node's flag: false until an operation mode arrives
  std::vector<std::pair<Nanoseconds, Status>> ours, theirs;
  // /diagnostics levels per task: [task][level] count, and the first time of a non-OK level.
  std::map<std::string, std::map<int, int>> psim_levels, our_levels;
  std::map<std::string, double> psim_first_bad, our_first_bad;
  int map_messages = 0, commands = 0, waited = 0;

  while (reader.has_next()) {
    const auto m = reader.read_next();
    const Nanoseconds now = log_time(*m);
    if (!origin) origin = now;
    const double t = static_cast<double>(now - *origin) * 1e-9;
    const auto & topic = m->topic_name;
    if (topic == t_map) {
      const auto bin = deserialize<autoware_map_msgs::msg::LaneletMapBin>(*m);
      if (!validation) validation.emplace(std::vector<std::string>{config + "/control/control_validator/control_validator.param.yaml", vehicle_info}, now);
      validation->set_lanelet_map(autoware::experimental::lanelet2_utils::remove_const(
        autoware::experimental::lanelet2_utils::from_autoware_map_msgs(bin)));
      ++map_messages;
    } else if (topic == t_kin) {
      in.kinematics = deserialize<nav_msgs::msg::Odometry>(*m);
      have_kin = true;
    } else if (topic == t_acc) {
      in.acceleration = deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m);
      have_acc = true;
    } else if (topic == t_pred) {
      auto predicted = deserialize<lockstep_runner::Trajectory>(*m);
      if (predicted_offset != 0.0) {
        for (auto & p : predicted.points) {
          const auto & q = p.pose.orientation;
          const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          p.pose.position.x -= predicted_offset * std::sin(yaw);
          p.pose.position.y += predicted_offset * std::cos(yaw);
        }
      }
      in.predicted = std::move(predicted);
    } else if (topic == t_ref) {
      in.reference = deserialize<lockstep_runner::Trajectory>(*m);
    } else if (topic == t_mode) {
      const auto mode = deserialize<OperationModeState>(*m);
      autonomous = mode.mode == OperationModeState::AUTONOMOUS && mode.is_autoware_control_enabled;
    } else if (topic == t_cmd) {
      ++commands;
      if (!validation) validation.emplace(std::vector<std::string>{config + "/control/control_validator/control_validator.param.yaml", vehicle_info}, now);
      if (!have_kin || !have_acc) {
        ++waited;
        continue;
      }
      in.control_cmd = deserialize<lockstep_runner::Control>(*m);
      in.autonomous_control_enabled = autonomous;
      if (!validation->validate(now, in)) {
        ++waited;
        continue;
      }
      ours.emplace_back(now, validation->status());
      for (const auto & d : validation->diagnostics(now).status) {
        our_levels[d.name][d.level]++;
        if (d.level != 0 && !our_first_bad.count(d.name)) our_first_bad[d.name] = t;
      }
    } else if (topic == t_status) {
      const auto s = deserialize<Status>(*m);
      theirs.emplace_back(ns(s.stamp), s);
    } else if (topic == t_diag) {
      const auto array = deserialize<diagnostic_msgs::msg::DiagnosticArray>(*m);
      for (const auto & d : array.status) {
        if (d.name.rfind("control_validator: control_validation_", 0) != 0) continue;
        psim_levels[d.name][d.level]++;
        if (d.level != 0 && !psim_first_bad.count(d.name)) psim_first_bad[d.name] = t;
      }
    }
  }

  std::printf("map messages %d, control commands %d (waited %d), validations: ours %zu, psim %zu\n",
    map_messages, commands, waited, ours.size(), theirs.size());

  // Pair each psim status with our validation nearest in time.
  struct Pair { double t; const Status * psim; const Status * mine; double gap_ms; };
  std::vector<Pair> pairs;
  size_t j = 0;
  for (const auto & [stamp, s] : theirs) {
    while (j + 1 < ours.size() && std::abs(ours[j + 1].first - stamp) <= std::abs(ours[j].first - stamp)) ++j;
    if (ours.empty()) break;
    const double gap = std::abs(static_cast<double>(ours[j].first - stamp)) * 1e-6;
    if (gap > 15.0) continue;
    pairs.push_back({static_cast<double>(stamp - *origin) * 1e-9, &s, &ours[j].second, gap});
  }
  std::printf("paired %zu of %zu psim statuses (within 15 ms)\n", pairs.size(), theirs.size());

  int total_mismatch = 0;
  for (const auto & f : flags) {
    int mismatch = 0, psim_true = 0, our_true = 0;
    double first = -1;
    for (const auto & p : pairs) {
      const bool a = f.get(*p.psim), b = f.get(*p.mine);
      psim_true += a;
      our_true += b;
      if (a != b) {
        ++mismatch;
        if (first < 0) first = p.t;
      }
    }
    total_mismatch += mismatch;
    std::printf("  %-32s psim true %5d, ours true %5d, mismatches %4d%s\n", f.name, psim_true, our_true, mismatch,
      first >= 0 ? (" (first at " + std::to_string(first) + " s)").c_str() : "");
  }
  for (const auto & v : values) {
    double max_diff = 0, at = 0;
    for (const auto & p : pairs) {
      const double d = std::abs(v.get(*p.psim) - v.get(*p.mine));
      if (d > max_diff) { max_diff = d; at = p.t; }
    }
    std::printf("  %-32s max |psim - ours| %.6g (at %.3f s)\n", v.name, max_diff, at);
  }
  std::printf("diagnostics (task: psim OK/WARN/ERROR [first non-OK s] | ours ...):\n");
  for (const auto & [name, levels] : psim_levels) {
    auto & mine = our_levels[name];
    const auto first = [](const std::map<std::string, double> & m, const std::string & k) {
      const auto it = m.find(k);
      return it == m.end() ? std::string("-") : std::to_string(it->second);
    };
    std::printf("  %-58s psim %d/%d/%d [%s] | ours %d/%d/%d [%s]\n", name.c_str(), levels.count(0) ? levels.at(0) : 0,
      levels.count(1) ? levels.at(1) : 0, levels.count(2) ? levels.at(2) : 0, first(psim_first_bad, name).c_str(),
      mine[0], mine[1], mine[2], first(our_first_bad, name).c_str());
  }
  if (!csv.empty()) {
    std::ofstream out(csv);
    out << "t,gap_ms";
    for (const auto & f : flags) out << ",psim_" << f.name << ",ours_" << f.name;
    for (const auto & v : values) out << ",psim_" << v.name << ",ours_" << v.name;
    out << "\n";
    for (const auto & p : pairs) {
      out << p.t << "," << p.gap_ms;
      for (const auto & f : flags) out << "," << f.get(*p.psim) << "," << f.get(*p.mine);
      for (const auto & v : values) out << "," << v.get(*p.psim) << "," << v.get(*p.mine);
      out << "\n";
    }
  }
  std::printf("RESULT: %d flag mismatch(es) over %zu pairs\n", total_mismatch, pairs.size());
  rclcpp::shutdown();
  return 0;
}
