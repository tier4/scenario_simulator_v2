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

// Numerical checks of the headless ego's entry points for the lockstep runner: setEgoState, the
// steering angle read-out and the wheel base of the delay model. Only the headless Interpreter is
// brought up (no GPU, no Autoware component), stepped by Interpreter::step() without spinning.
//
// Each check prints "[check] OK: ..." or "[check] FAIL: ..."; the exit code is the number of failed
// checks. --dump writes the ego's state after every step as hexadecimal floats, so two runs can be
// compared bit for bit with cmp.
//
//   lockstep_ego_check --osc <scenario.xosc> --out <dir> --vehicle-info <vehicle_info.param.yaml>
//     --simulator-model <simulator_model.param.yaml> [--dump <file>]
//     --ros-args --params-file <simulator_model.param.yaml> --params-file <vehicle_info.param.yaml>
//     -p vehicle_model_type:=DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER

#include <lifecycle_msgs/msg/state.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <openscenario_interpreter/openscenario_interpreter.hpp>
#include <rcl_yaml_param_parser/parser.h>
#include <rclcpp/rclcpp.hpp>

#include <Eigen/Geometry>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_for_diffusion_planner.hpp>

#include <autoware_vehicle_msgs/msg/gear_command.hpp>

#include <cmath>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
using openscenario_interpreter::Interpreter;
using ParamMap = std::unordered_map<std::string, rclcpp::Parameter>;
namespace headless = openscenario_interpreter::headless;
namespace sim = autoware::simulator::simple_planning_simulator;

constexpr double frame_rate = 30.0;
int failures = 0;

void check(const std::string & name, const std::function<std::string()> & body)
{
  try {
    std::printf("[%s] OK: %s\n", name.c_str(), body().c_str());
  } catch (const std::exception & error) {
    ++failures;
    std::printf("[%s] FAIL: %s\n", name.c_str(), error.what());
  }
  std::fflush(stdout);
}

void expect(bool condition, const std::string & what)
{
  if (!condition) throw std::runtime_error(what);
}

ParamMap load_param_map(const std::string & yaml_path)
{
  rcl_params_t * params = rcl_yaml_node_struct_init(rcl_get_default_allocator());
  if (!rcl_parse_yaml_file(yaml_path.c_str(), params)) {
    rcl_yaml_node_struct_fini(params);
    throw std::runtime_error("failed to parse " + yaml_path);
  }
  const auto map = rclcpp::parameter_map_from(params, "");
  rcl_yaml_node_struct_fini(params);
  ParamMap flat;
  for (const auto & [ns, list] : map) {
    for (const auto & p : list) flat[p.get_name()] = p;
  }
  return flat;
}

template <typename T>
T param_or(const ParamMap & p, const std::string & name, const T & fallback)
{
  const auto it = p.find(name);
  return it == p.end() ? fallback : it->second.get_value<T>();
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

// The ego's delay model integrates its yaw in the frame of the spawn pose, which is tilted on a
// slope; the map yaw is the heading of R0 (cos yaw, sin yaw, 0) projected onto the map's xy plane.
// Its inverse gives the model's yaw back from the map yaw.
struct InitialFrame
{
  Eigen::Matrix3d r0;
  Eigen::Vector3d p0;
  explicit InitialFrame(const geometry_msgs::msg::Pose & pose)
  : r0(Eigen::Quaterniond(
         pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
         .toRotationMatrix()),
    p0(pose.position.x, pose.position.y, pose.position.z)
  {
  }
  // The model's (X, Y) after a step, from the map positions before (previous) and after (current)
  // it. A step writes p0 + R0 (X, Y, zr), zr being the previous position's z in the initial frame,
  // and canonicalization then rewrites z only, so x and y give X and Y back exactly.
  Eigen::Vector2d model_xy(const geometry_msgs::msg::Point & current, const geometry_msgs::msg::Point & previous) const
  {
    const double zr =
      (r0.transpose() * (Eigen::Vector3d(previous.x, previous.y, previous.z) - p0)).z();
    Eigen::Matrix2d a;
    a << r0(0, 0), r0(0, 1), r0(1, 0), r0(1, 1);
    const Eigen::Vector2d b(
      current.x - p0.x() - r0(0, 2) * zr, current.y - p0.y() - r0(1, 2) * zr);
    return a.lu().solve(b);
  }
  double relative_yaw(double map_yaw) const
  {
    const Eigen::Vector3d c0 = r0.col(0), c1 = r0.col(1);
    const double a = std::cos(map_yaw) * c0.y() - std::sin(map_yaw) * c0.x();
    const double b = std::cos(map_yaw) * c1.y() - std::sin(map_yaw) * c1.x();
    double yaw = std::atan2(-a, b);
    const Eigen::Vector3d h = std::cos(yaw) * c0 + std::sin(yaw) * c1;
    if (h.x() * std::cos(map_yaw) + h.y() * std::sin(map_yaw) < 0.0) yaw = std::atan2(a, -b);
    return yaw;
  }
};

std::string str(double value)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.9g", value);
  return buffer;
}

// The same delay model as the ego's, built from the same files and seeded the same way, to compare
// the ego's speed and steering angle with bit for bit.
struct Reference
{
  std::unique_ptr<sim::SimModelDelaySteerAccGearedForDiffusionPlanner> model;
  double steer_bias;
  double k_us;

  Reference(const ParamMap & p, double wheel_base, double step_time)
  {
    const std::string ns =
      "delay_steer_acc_geared_for_diffusion_planner.v" +
      std::to_string(param_or<int64_t>(p, "delay_steer_acc_geared_for_diffusion_planner.version", 1)) +
      ".";
    steer_bias = param_or<double>(p, ns + "steer_bias", 0.0);
    k_us = param_or<double>(p, ns + "k_us", 0.0);
    model = std::make_unique<sim::SimModelDelaySteerAccGearedForDiffusionPlanner>(
      param_or<double>(p, "vel_lim", 50.0), param_or<double>(p, "steer_lim", 1.0),
      param_or<double>(p, "vel_rate_lim", 7.0), param_or<double>(p, "steer_rate_lim", 5.0),
      wheel_base, step_time, param_or<double>(p, ns + "acc_time_delay", 0.1),
      param_or<double>(p, ns + "acc_time_constant", 0.1),
      param_or<double>(p, ns + "steer_time_delay", 0.24),
      param_or<double>(p, ns + "steer_time_constant", 0.27),
      param_or<double>(p, ns + "steer_dead_band", 0.0), steer_bias,
      param_or<double>(p, ns + "debug_acc_scaling_factor", 1.0),
      param_or<double>(p, ns + "debug_steer_scaling_factor", 1.0), k_us,
      param_or<double>(p, ns + "xy_heading_rate_coeff", 0.0),
      param_or<bool>(p, ns + "use_rk4", false));
  }
  SimModelInterface & base() { return *model; }
  void seed(double v, double a, double steer)
  {
    Eigen::VectorXd state = Eigen::VectorXd::Zero(base().getDimX());
    state(3) = v;
    state(5) = a;
    state(6) = a;
    base().setState(state);
    model->holdSteer(steer);
    model->resetStateQueues();
    model->setInputQueues(
      std::deque<double>(model->getAccQueueSize(), a),
      std::deque<double>(model->getSteerQueueSize(), steer));
  }
  void step(double acceleration, double steering, double dt)
  {
    Eigen::VectorXd input = Eigen::VectorXd::Zero(base().getDimU());
    input(0) = acceleration;
    input(1) = autoware_vehicle_msgs::msg::GearCommand::DRIVE;
    input(3) = steering;
    base().setGear(autoware_vehicle_msgs::msg::GearCommand::DRIVE);
    base().setInput(input);
    base().update(dt);
  }
};

struct Options
{
  std::string osc, out, vehicle_info, simulator_model, dump;
};

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") break;
    if (i + 1 >= argc) throw std::runtime_error("no value for " + arg);
    const std::string value = argv[++i];
    if (arg == "--osc") o.osc = value;
    else if (arg == "--out") o.out = value;
    else if (arg == "--vehicle-info") o.vehicle_info = value;
    else if (arg == "--simulator-model") o.simulator_model = value;
    else if (arg == "--dump") o.dump = value;
    else throw std::runtime_error("unknown option " + arg);
  }
  if (o.osc.empty() || o.out.empty() || o.vehicle_info.empty() || o.simulator_model.empty()) {
    throw std::runtime_error("--osc, --out, --vehicle-info and --simulator-model are required");
  }
  return o;
}
}  // namespace

int main(int argc, char ** argv)
{
  const Options options = parse(argc, argv);
  rclcpp::init(argc, argv);
  const double dt = 1.0 / frame_rate;
  const auto vehicle_params = load_param_map(options.vehicle_info);
  const auto model_params = load_param_map(options.simulator_model);
  const double wheel_base = vehicle_params.at("wheel_base").get_value<double>();
  FILE * dump = options.dump.empty() ? nullptr : std::fopen(options.dump.c_str(), "w");

  rclcpp::NodeOptions node_options;
  node_options.append_parameter_override("osc_path", options.osc);
  node_options.append_parameter_override("local_frame_rate", frame_rate);
  node_options.append_parameter_override("local_real_time_factor", 1.0);
  node_options.append_parameter_override("output_directory", options.out);
  node_options.append_parameter_override("headless", true);
  node_options.append_parameter_override("consider_pose_by_road_slope", false);
  auto interpreter = std::make_shared<Interpreter>(node_options);
  interpreter->configure();
  interpreter->activate();
  if (interpreter->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    std::printf("[interpreter] FAIL: not active\n");
    return 1;
  }

  int steps = 0;
  auto step = [&](double acceleration, double steering) {
    headless::setEgoControlCommand("ego", acceleration, steering);
    if (interpreter->step() != Interpreter::StepOutcome::running) {
      throw std::runtime_error(
        "the scenario ended at step " + std::to_string(steps) + ": " + interpreter->resultKind());
    }
    ++steps;
    if (dump) {
      const auto ego = headless::entityState("ego");
      const auto & p = ego.pose;
      std::fprintf(
        dump, "%d %a %a %a %a %a %a %a %a %a %a %a\n", steps, p.position.x, p.position.y,
        p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w,
        ego.twist.linear.x, ego.twist.angular.z, ego.accel.linear.x,
        headless::egoSteeringAngle("ego"));
    }
    return headless::entityState("ego");
  };

  // The spawn pose, which the ego's model takes as its initial frame.
  const InitialFrame frame(headless::entityState("ego").pose);

  // 0. The wheel base comes from vehicle_info.param.yaml, not from the scenario's axles.
  check("wheel_base", [&] {
    const double used = headless::egoVehicleModelWheelBase("ego");
    const double axles = headless::entityState("ego").wheel_base;
    expect(used == wheel_base, "the model uses " + str(used) + " m, the file says " + str(wheel_base));
    return "model " + str(used) + " m = vehicle_info " + str(wheel_base) + " m (scenario axles " +
           str(axles) + " m)";
  });

  Reference reference(model_params, wheel_base, dt);

  // 1. Initial speed: set before the first step (the model does not exist yet), then accelerate
  //    and brake. Speed and steering must equal the reference model's bit for bit at every step.
  std::string note_target;
  check("initial_speed", [&] {
    // A state other than the spawn's in every field (0.5 m ahead, turned by 0.02 rad, steering
    // 0.03 rad), so that the seed applied when the model is built is told from the default one.
    const auto start = headless::entityState("ego");
    const double spawn_yaw = yaw_of(start.pose.orientation);
    // The initial speed is the scenario's (its Init SpeedAction), read through the bridge.
    const auto target_speed = headless::egoTargetSpeed("ego");
    expect(target_speed.has_value(), "the scenario sets no initial speed for the ego");
    const double v0 = *target_speed, a0 = 0.5, steer0 = 0.03, yaw0 = spawn_yaw + 0.02;
    note_target = "egoTargetSpeed " + str(v0) + " m/s; ";
    const double x0 = start.pose.position.x + 0.5 * std::cos(spawn_yaw);
    const double y0 = start.pose.position.y + 0.5 * std::sin(spawn_yaw);
    headless::setEgoState("ego", x0, y0, start.pose.position.z, yaw0, v0, a0, steer0);
    const auto set = headless::entityState("ego");
    expect(set.twist.linear.x == v0, "speed after set " + str(set.twist.linear.x));
    expect(set.accel.linear.x == a0, "acceleration after set " + str(set.accel.linear.x));
    expect(set.pose.position.x == x0 && set.pose.position.y == y0, "position after set");
    expect(headless::egoSteeringAngle("ego") == steer0, "steering angle before the first step");
    reference.seed(v0, a0, steer0);
    std::ostringstream note;
    note << note_target << "queues acc " << reference.model->getAccQueueSize() << " steer "
         << reference.model->getSteerQueueSize() << "; v";
    const std::vector<std::pair<int, double>> plan{{15, 0.0}, {15, 1.0}, {30, -1.5}};
    for (const auto & [count, acceleration] : plan) {
      for (int i = 0; i < count; ++i) {
        const auto ego = step(acceleration, 0.0);
        reference.step(acceleration, 0.0, dt);
        if (steps == 1) {
          // The first step starts from the set pose, heading along the set yaw.
          const Eigen::Vector2d before =
            (frame.r0.transpose() *
             (Eigen::Vector3d(set.pose.position.x, set.pose.position.y, set.pose.position.z) -
              frame.p0))
              .head<2>();
          const Eigen::Vector2d after = frame.model_xy(ego.pose.position, set.pose.position);
          const double heading = std::atan2(after.y() - before.y(), after.x() - before.x());
          const double travelled = (after - before).norm();
          expect(
            std::abs(wrap(heading - frame.relative_yaw(yaw0))) < 1e-9,
            "first step heads " + str(heading) + ", not the set yaw " +
              str(frame.relative_yaw(yaw0)));
          expect(
            std::abs(travelled - v0 * dt) < 1e-9,
            "first step moves " + str(travelled) + " m, not v0 dt " + str(v0 * dt));
          note << " " << str(ego.twist.linear.x) << "(1, moved " << str(travelled)
               << " m from the set pose along the set yaw)";
        }
        const double expected = reference.base().getVx();
        const double expected_steer = reference.base().getSteer();
        const double steer = headless::egoSteeringAngle("ego");
        if (ego.twist.linear.x != expected || steer != expected_steer) {
          throw std::runtime_error(
            "step " + std::to_string(steps) + ": v " + str(ego.twist.linear.x) + " steer " +
            str(steer) + " != reference " + str(expected) + " " + str(expected_steer));
        }
      }
      note << " -> " << str(reference.base().getVx()) << " after " << count << " at "
           << str(acceleration);
    }
    note << " m/s, steering " << str(steer0) << " -> " << str(reference.base().getSteer())
         << "; v and steering = reference at all " << steps << " steps";
    return note.str();
  });

  // 2. Steering angle read-out and yaw rate. setEgoState with a steering angle (now with the model
  //    built), hold that command, and measure the yaw rate from the pose. The model's yaw rate is
  //    v tan(delta + steer_bias) / (L + k_us v^2), delta being the reported angle (no understeer
  //    compensation is configured, so it is the steer state).
  auto turn = [&](double v, double delta, int count) {
    auto ego = headless::entityState("ego");
    headless::setEgoState(
      "ego", ego.pose.position.x, ego.pose.position.y, ego.pose.position.z,
      yaw_of(ego.pose.orientation), v, 0.0, delta);
    const double read = headless::egoSteeringAngle("ego");
    expect(read == delta, "steering angle read back " + str(read) + " != set " + str(delta));
    // The model integrates X += v cos(yaw) dt (Euler), so the heading of each step's (dX, dY) is
    // the yaw at its start, and the yaw rate is the change of that heading per step.
    std::vector<geometry_msgs::msg::Point> positions{headless::entityState("ego").pose.position};
    std::vector<double> steers, speeds, map_yaws{yaw_of(headless::entityState("ego").pose.orientation)};
    for (int i = 0; i < count; ++i) {
      steers.push_back(headless::egoSteeringAngle("ego"));
      speeds.push_back(headless::entityState("ego").twist.linear.x);
      ego = step(0.0, delta);
      positions.push_back(ego.pose.position);
      map_yaws.push_back(yaw_of(ego.pose.orientation));
    }
    std::vector<double> headings;
    for (int i = 1; i <= count; ++i) {
      const Eigen::Vector2d now = frame.model_xy(positions[i], positions[i - 1]);
      const Eigen::Vector2d before =
        i == 1 ? Eigen::Vector2d((frame.r0.transpose() * (Eigen::Vector3d(positions[0].x, positions[0].y, positions[0].z) - frame.p0)).head<2>())
               : frame.model_xy(positions[i - 1], positions[i - 2]);
      headings.push_back(std::atan2(now.y() - before.y(), now.x() - before.x()));
    }
    double rate_sum = 0.0, map_rate_sum = 0.0, steer_sum = 0.0, v_sum = 0.0;
    for (int i = 0; i + 1 < count; ++i) {
      rate_sum += wrap(headings[i + 1] - headings[i]) / dt;
      map_rate_sum += wrap(map_yaws[i + 2] - map_yaws[i + 1]) / dt;
      steer_sum += steers[i];
      v_sum += speeds[i];
    }
    const int n = count - 1;
    const double measured = rate_sum / n, steer = steer_sum / n, speed = v_sum / n;
    const double map_rate = map_rate_sum / n;
    const double exact = speed * std::tan(steer + reference.steer_bias) /
                         (wheel_base + reference.k_us * speed * speed);
    const double bare = speed * std::tan(steer) / wheel_base;
    const double axles = headless::entityState("ego").wheel_base;
    const double other = speed * std::tan(steer + reference.steer_bias) /
                         (axles + reference.k_us * speed * speed);
    expect(
      std::abs(measured - exact) <= 1e-7 * std::abs(exact),
      "yaw rate " + str(measured) + " != model formula " + str(exact));
    std::ostringstream note;
    note << "v " << str(speed) << " delta " << str(steer) << ": measured " << str(measured)
         << " rad/s, v tan(d+b)/(L+k v^2) " << str(exact) << " (L " << str(wheel_base)
         << "), v tan(d)/L " << str(bare) << " (" << str(100.0 * (measured / bare - 1.0))
         << " %), with the scenario's axles L " << str(axles) << " " << str(other) << " (" << str(100.0 * (measured / other - 1.0))
         << " %); map yaw rate " << str(map_rate) << " (" << str(100.0 * (map_rate / measured - 1.0))
         << " %, tilt of the spawn frame and canonicalization)";
    return note.str();
  };
  check("steering_readout", [&] {
    const double before = headless::egoSteeringAngle("ego");
    // A step of the steering command: the read-out follows the delay model's steer state.
    auto ego = headless::entityState("ego");
    headless::setEgoState(
      "ego", ego.pose.position.x, ego.pose.position.y, ego.pose.position.z,
      yaw_of(ego.pose.orientation), 2.0, 0.0, 0.0);
    reference.seed(2.0, 0.0, 0.0);
    std::ostringstream note;
    note << "before " << str(before) << "; command 0.1 rad:";
    for (int i = 0; i < 10; ++i) {
      step(0.0, 0.1);
      reference.step(0.0, 0.1, dt);
      const double read = headless::egoSteeringAngle("ego");
      const double expected = reference.base().getSteer();
      if (read != expected) {
        throw std::runtime_error(
          "step " + std::to_string(steps) + ": steering " + str(read) + " != reference " +
          str(expected));
      }
      if (i < 3 || i == 9) note << " " << str(read);
    }
    note << " (= reference at each step)";
    return note.str();
  });
  check("yaw_rate_slow", [&] { return turn(1.0, 0.05, 30); });
  check("yaw_rate_fast", [&] { return turn(5.0, 0.05, 30); });

  // A yaw set at standstill comes back unchanged after a step, wherever the ego is on the slope
  // (the seed inverts the reconstruction of the map pose).
  check("yaw_roundtrip", [&] {
    std::ostringstream note;
    note << "map yaw - set yaw (after the set / after 1 / 2 standstill steps):";
    for (const double offset : {0.0, 0.5, -2.0, 3.0}) {
      const auto ego = headless::entityState("ego");
      const double yaw = wrap(yaw_of(ego.pose.orientation) + offset);
      headless::setEgoState(
        "ego", ego.pose.position.x, ego.pose.position.y, ego.pose.position.z, yaw, 0.0, 0.0, 0.0);
      const double at_set = wrap(yaw_of(headless::entityState("ego").pose.orientation) - yaw);
      const double first = wrap(yaw_of(step(0.0, 0.0).pose.orientation) - yaw);
      const double second = wrap(yaw_of(step(0.0, 0.0).pose.orientation) - yaw);
      note << " [" << str(at_set) << " / " << str(first) << " / " << str(second) << "]";
      expect(
        std::abs(first - at_set) < 1e-12 && second == first,
        "offset " + str(offset) + ": " + str(at_set) + " / " + str(first) + " / " + str(second));
    }
    return note.str() + " rad (offsets 0, 0.5, -2, 3 rad from the current heading)";
  });

  // 3. Preroll: follow a synthetic recording (straight at 3 m/s along the current heading) by
  //    setting the state after every step, then hand over to the command. After each set the ego
  //    reads back exactly what was set.
  check("preroll", [&] {
    const auto start = headless::entityState("ego");
    const double yaw = yaw_of(start.pose.orientation);
    double x = start.pose.position.x, y = start.pose.position.y;
    const double z = start.pose.position.z, v = 3.0;
    for (int i = 0; i < 15; ++i) {
      headless::setEgoState("ego", x, y, z, yaw, v, 0.0, 0.0);
      const auto set = headless::entityState("ego");
      expect(
        set.pose.position.x == x && set.pose.position.y == y && set.twist.linear.x == v &&
          headless::egoSteeringAngle("ego") == 0.0,
        "state not read back at preroll step " + std::to_string(i));
      step(-2.0, 0.2);  // a controller fighting the recording; its commands are dropped
      x += v * dt * std::cos(yaw);
      y += v * dt * std::sin(yaw);
    }
    headless::setEgoState("ego", x, y, z, yaw, v, 0.0, 0.0);
    reference.seed(v, 0.0, 0.0);
    for (int i = 0; i < 15; ++i) {
      const auto ego = step(-0.5, 0.0);
      reference.step(-0.5, 0.0, dt);
      expect(
        ego.twist.linear.x == reference.base().getVx() &&
          headless::egoSteeringAngle("ego") == reference.base().getSteer(),
        "after the handover, step " + std::to_string(i) + " differs from a fresh model");
    }
    return "15 steps followed, then 15 steps after the handover = a model seeded fresh (v " +
           str(reference.base().getVx()) + ")";
  });

  if (dump) std::fclose(dump);
  std::printf("RESULT: %d check(s) failed, %d steps\n", failures, steps);
  interpreter->deactivate();
  rclcpp::shutdown();
  return failures;
}
