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

// The lockstep closed loop with everything from planning to the control command outside the process: the
// headless SSv2 (scenario and ego vehicle model) and the recorded objects and signals here, a policy
// server (policy_client.hpp) on the other end of a unix socket. One thread on an integer-nanosecond
// clock the runner owns, as lockstep_runner; on a tick, in this order:
//   1. SSv2 frame: Interpreter::step() integrates the ego over the last frame with the command it holds,
//      and the ego is read back
//   2. recorded objects and traffic signals
//   3. the policy, when a plan or a command is due: it gets every message since its last call and returns
//      the plan (with its turn indicator) and the command, which holds for the next step
//
// There is no vehicle_cmd_gate, control_validator or MRM, so the bag has neither /diagnostics nor
// /api/fail_safe/mrm_state: what was not judged is absent, not NORMAL.
//
//   lockstep_policy_runner --osc <scenario.xosc> --section <section.json> --out <dir> --socket <path>
//     --vehicle-info <vehicle_info.param.yaml> --simulator-model <simulator_model.param.yaml>
//     [--route <route.json>]  (default: route.json next to section.json)
//     [--objects replayer|reproducer] [--frame-period-ns N] [--plan-period-ns N]
//     [--max-sim-s S] [--preroll-s S] [--ready-timeout-s S] [--tick-timeout-s S]
//     [--mcap-profile full|eval] [--trace <file> | --no-trace]
// The control period is the policy's (its ready answer).
//
// Outputs and exit codes are lockstep_runner's. A policy that fails, does not answer in time or returns a
// non-finite command is the JUnit <error> "Policy", exit 2.

#include "ego_adapter.hpp"
#include "param_map.hpp"
#include "policy_client.hpp"
#include "run_support.hpp"

#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <array>
#include <iostream>

namespace
{
using namespace lockstep_runner::run_support;  // NOLINT: the part shared with lockstep_runner
using lockstep_runner::ControlCommand;
using lockstep_runner::EgoState;
using lockstep_runner::Nanoseconds;
using lockstep_runner::PolicyError;
using lockstep_runner::Schedule;
using lockstep_runner::Timeline;
using openscenario_interpreter::Interpreter;

using autoware_control_msgs::msg::Control;
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;
using autoware_planning_msgs::msg::Trajectory;
using autoware_vehicle_msgs::msg::SteeringReport;
using autoware_vehicle_msgs::msg::TurnIndicatorsCommand;
using autoware_vehicle_msgs::msg::TurnIndicatorsReport;
using geometry_msgs::msg::AccelWithCovarianceStamped;

struct Options
{
  std::string osc, section, route, out, vehicle_info, simulator_model, socket, trace;
  Nanoseconds frame_period_ns = 33'333'333;  // psim's SSv2 runs at 30 Hz, which is no integer ns
  Nanoseconds plan_period_ns = 100'000'000;
  std::optional<double> max_sim_s;  // default: replay_ego_duration + horizon_s + 15 s
  std::optional<double> preroll_s;  // default: replay_ego_duration of section.json
  double ready_timeout_s = 300.0;   // the policy loads its model and the map
  double tick_timeout_s = 60.0;
  std::string objects_mode = "replayer";
  std::string mcap_profile = "full";
  bool no_trace = false;
};

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--no-trace") {
      o.no_trace = true;
      continue;
    }
    if (i + 1 >= argc) throw std::runtime_error("no value for " + arg);
    const std::string value = argv[++i];
    if (arg == "--osc") o.osc = value;
    else if (arg == "--section") o.section = value;
    else if (arg == "--route") o.route = value;
    else if (arg == "--out") o.out = value;
    else if (arg == "--vehicle-info") o.vehicle_info = value;
    else if (arg == "--simulator-model") o.simulator_model = value;
    else if (arg == "--socket") o.socket = value;
    else if (arg == "--trace") o.trace = value;
    else if (arg == "--frame-period-ns") o.frame_period_ns = std::stoll(value);
    else if (arg == "--plan-period-ns") o.plan_period_ns = std::stoll(value);
    else if (arg == "--max-sim-s") o.max_sim_s = std::stod(value);
    else if (arg == "--preroll-s") o.preroll_s = std::stod(value);
    else if (arg == "--ready-timeout-s") o.ready_timeout_s = std::stod(value);
    else if (arg == "--tick-timeout-s") o.tick_timeout_s = std::stod(value);
    else if (arg == "--objects") o.objects_mode = value;
    else if (arg == "--mcap-profile") o.mcap_profile = value;
    else throw std::runtime_error("unknown option " + arg);
  }
  for (const auto & [name, value] :
       {std::pair<const char *, const std::string &>{"--osc", o.osc}, {"--section", o.section}, {"--out", o.out},
        {"--vehicle-info", o.vehicle_info}, {"--simulator-model", o.simulator_model}, {"--socket", o.socket}}) {
    if (value.empty()) throw std::runtime_error(std::string(name) + " is required");
  }
  if (o.frame_period_ns <= 0 || o.plan_period_ns <= 0) throw std::runtime_error("periods must be positive");
  if (o.objects_mode != "replayer" && o.objects_mode != "reproducer") {
    throw std::runtime_error("--objects takes replayer or reproducer");
  }
  if (o.mcap_profile != "full" && o.mcap_profile != "eval") {
    throw std::runtime_error("--mcap-profile takes full or eval");
  }
  if (o.route.empty()) o.route = (fs::path(o.section).parent_path() / "route.json").string();
  if (!o.no_trace && o.trace.empty()) o.trace = (fs::path(o.out) / "lockstep_trace.txt").string();
  return o;
}

// A finite number of the policy's answer.
double number(const nlohmann::json & object, const char * name)
{
  const auto it = object.find(name);
  if (it == object.end() || !it->is_number() || !std::isfinite(it->get<double>())) {
    throw PolicyError(std::string("the policy returned no finite ") + name);
  }
  return it->get<double>();
}

// {"points": [[t [s], x, y, yaw (map), velocity, acceleration], ...]}, at the ego's height.
Trajectory to_trajectory(const nlohmann::json & plan, double z, const builtin_interfaces::msg::Time & stamp)
{
  Trajectory trajectory;
  trajectory.header.stamp = stamp;
  trajectory.header.frame_id = "map";
  const auto points = plan.find("points");
  if (points == plan.end() || !points->is_array() || points->empty()) {
    throw PolicyError("the policy returned a plan without points");
  }
  for (const auto & row : *points) {
    if (!row.is_array() || row.size() != 6) throw PolicyError("a plan's point is not [t, x, y, yaw, v, a]");
    std::array<double, 6> v;
    for (size_t i = 0; i < v.size(); ++i) {
      if (!row[i].is_number() || !std::isfinite(row[i].get<double>())) {
        throw PolicyError("the policy returned a plan with a non-finite value");
      }
      v[i] = row[i].get<double>();
    }
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.time_from_start = rclcpp::Duration(std::chrono::nanoseconds(std::llround(v[0] * 1e9)));
    point.pose.position.x = v[1];
    point.pose.position.y = v[2];
    point.pose.position.z = z;
    point.pose.orientation.z = std::sin(v[3] / 2.0);
    point.pose.orientation.w = std::cos(v[3] / 2.0);
    point.longitudinal_velocity_mps = static_cast<float>(v[4]);
    point.acceleration_mps2 = static_cast<float>(v[5]);
    trajectory.points.push_back(point);
  }
  return trajectory;
}

int run(const Options & options)
{
  const auto wall_begin = std::chrono::steady_clock::now();
  Timings timings;
  const fs::path out(options.out);
  const fs::path junit_dir = out / "scenario_test_runner";
  fs::create_directories(junit_dir);
  // The scenario runs from the output folder: the JUnit suite is named after the folder the xosc is in.
  const fs::path osc = out / "scenario.xosc";
  if (fs::weakly_canonical(options.osc) != fs::weakly_canonical(osc)) {
    fs::copy_file(options.osc, osc, fs::copy_options::overwrite_existing);
  }

  // --- Inputs ---
  const auto section = read_json(options.section);
  lockstep_runner::ReplayConfig replay;
  replay.bag_path = section.at("bag");
  replay.replay_start_time = section.at("replay_start_time");
  replay.replay_ego_duration = section.value("replay_ego_duration", 0.0);
  lockstep_runner::Reproducer * reproducer = nullptr;
  std::unique_ptr<lockstep_runner::RecordedObjects> recorded;
  if (options.objects_mode == "reproducer") {
    auto made = lockstep_runner::make_reproducer(replay);
    reproducer = made.get();
    recorded = std::move(made);
  } else {
    recorded = lockstep_runner::make_replayer(replay);
  }
  auto recorded_ego = lockstep_runner::make_recorded_ego(replay);
  const auto bag_ego = [&](Nanoseconds scenario_t) { return recorded_ego->at(scenario_t); };
  auto recorded_signals = lockstep_runner::make_recorded_traffic_signals(replay);
  const Timeline timeline{recorded->epoch()};

  const double max_sim_s =
    options.max_sim_s.value_or(replay.replay_ego_duration + section.value("horizon_s", 0.0) + 15.0);
  const auto max_sim_ns = static_cast<Nanoseconds>(std::llround(max_sim_s * 1e9));
  if (!reproducer) recorded->at(max_sim_ns, EgoState{});  // read the whole window now, not in the loop
  const auto preroll_ns =
    static_cast<Nanoseconds>(std::llround(options.preroll_s.value_or(replay.replay_ego_duration) * 1e9));
  if (preroll_ns > 0 && !recorded_ego->has_steering()) {
    // SSv2 then derives the steering from the yaw rate (syncYawSteer), which the runner does not.
    throw std::runtime_error("the bag has no steering status for the preroll");
  }
  const Schedule frame{options.frame_period_ns, 0}, planner{options.plan_period_ns, 0};

  nlohmann::json vehicle;
  const auto vehicle_info = lockstep_runner::load_param_map(options.vehicle_info);
  for (const char * name : {"wheel_radius", "wheel_width", "wheel_base", "wheel_tread", "front_overhang", "rear_overhang",
                            "left_overhang", "right_overhang", "vehicle_height", "max_steer_angle"}) {
    vehicle[name] = lockstep_runner::required<double>(vehicle_info, name);
  }
  auto route = read_route(options.route, to_stamp(timeline.ros_time(0)));
  timings.phase("inputs");

  // --- The headless SSv2 ---
  lockstep_runner::PolicyClient policy(options.socket);
  lockstep_runner::declare_ego_parameters({options.vehicle_info, options.simulator_model});
  auto interpreter = start_interpreter(osc, frame.period, junit_dir);
  lockstep_runner::EgoAdapter ego(EGO_NAME);
  // However the run ends, deactivate while the ego and the entities' plugins still exist: an interpreter destroyed
  // while active crashes in their class loaders.
  struct Deactivation
  {
    Interpreter & interpreter;
    void operator()() const
    {
      if (interpreter.get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        interpreter.deactivate();
      }
    }
    ~Deactivation()
    {
      try {
        (*this)();
      } catch (const std::exception & error) {
        std::cerr << "lockstep_policy_runner: deactivate: " << error.what() << std::endl;
      }
    }
  } deactivate{*interpreter};
  {
    // From the recording when there is a preroll; otherwise where the Init actions placed the ego, at
    // the Init's speed.
    auto initial = ego.read();
    if (preroll_ns > 0) {
      initial = recorded_state(bag_ego, 0, frame.period);
    } else if (const auto speed = ego.target_speed()) {
      initial.longitudinal_velocity = *speed;
    }
    ego.initialize(initial);
    // Without vehicle_info's wheel_base the ego falls back to the xosc's axle spacing.
    if (std::abs(ego.vehicle_model_wheel_base() - vehicle["wheel_base"].get<double>()) > 1e-9) {
      throw std::runtime_error(
        "the ego's vehicle model has wheel base " + std::to_string(ego.vehicle_model_wheel_base()) + ", vehicle_info " +
        vehicle["wheel_base"].dump());
    }
    std::cout << "ego at start: (" << initial.x << ", " << initial.y << ") yaw " << initial.yaw << " v "
              << initial.longitudinal_velocity << std::endl;
    route.start_pose = to_odometry(ego.read(), route.header.stamp).pose.pose;
  }
  timings.phase("ssv2");

  // --- The policy ---
  policy.add(route, "autoware_planning_msgs/msg/LaneletRoute", TOPIC_ROUTE, timeline.ros_time(0));
  const auto ready = policy.request(
    {{"kind", "hello"}, {"epoch_ns", timeline.epoch}, {"map", scenario_lanelet2_map(osc.string())},
     {"vehicle", vehicle}, {"plan_period_ns", planner.period}, {"frame_period_ns", frame.period}},
    "ready", options.ready_timeout_s);
  const Schedule controller{ready.value("control_period_ns", Nanoseconds{0}), 0};
  if (controller.period <= 0) throw PolicyError("the policy named no control period");
  timings.phase("policy");
  std::cout << "policy: " << ready.value("name", "(unnamed)") << "\n";
  for (const auto & model : ready.value("models", nlohmann::json::array())) {
    // The line psim's launch.log has, which the leaderboard reads the model's identity from.
    std::cout << "Loaded model_path=" << model.value("path", "") << " (sha256=" << model.value("sha256", "") << ")\n";
  }
  std::cout << "periods [ns]: frame " << frame.period << ", planner " << planner.period << ", control "
            << controller.period << "\nepoch " << timeline.epoch << " ns, preroll "
            << static_cast<double>(preroll_ns) * 1e-9 << " s, max sim " << max_sim_s
            << " s, objects: " << options.objects_mode << std::endl;

  // --- The loop ---
  Output output(out / "scenario", options.trace, timeline, options.mcap_profile == "eval", !options.no_trace);
  output.write(route, TOPIC_ROUTE, 0);
  std::optional<builtin_interfaces::msg::Time> last_objects_stamp;
  std::uint8_t turn_report = TurnIndicatorsReport::DISABLE;
  EgoState state;
  std::vector<double> plan_ms, control_ms;
  size_t frames = 0, requests = 0, plans = 0, controls = 0;
  Nanoseconds max_drift_ns = 0;  // |SSv2's time - the runner's clock| over the steps
  // A message to the bag and to the policy.
  const auto hand = [&](const auto & message, const char * type, const char * topic, Nanoseconds t) {
    output.write(message, topic, t);
    policy.add(message, type, topic, timeline.ros_time(t));
  };
  const auto hand_signals = [&](const TrafficLightGroupArray & message, Nanoseconds t) {
    hand(message, "autoware_perception_msgs/msg/TrafficLightGroupArray", TOPIC_TRAFFIC_SIGNALS, t);
    output.trace("S", t, {static_cast<double>(message.traffic_light_groups.size())});
  };

  int exit_code = PASS;
  std::string end = "running";
  Nanoseconds t = 0;
  for (;; t = std::min({next_due(frame, t), next_due(planner, t), next_due(controller, t)})) {
    const auto stamp = to_stamp(timeline.ros_time(t));

    // 1. SSv2 frame
    if (frame.due(t)) {
      if (t > 0) {
        ++frames;
        if (timings.timed("ssv2 step", [&] { return interpreter->step(); }) != Interpreter::StepOutcome::running) {
          const auto kind = interpreter->resultKind();
          end = "scenario " + kind;
          exit_code = kind == "Pass" ? PASS : kind == "Failure" ? FAILURE : ERROR;
          break;
        }
        const auto sim_ns = static_cast<Nanoseconds>(std::llround(headless::simulationTime() * 1e9));
        max_drift_ns = std::max(max_drift_ns, std::abs(sim_ns - t));
        if (std::abs(sim_ns - t) > MAX_CLOCK_DRIFT_NS) {
          throw std::runtime_error(
            "SSv2's time " + std::to_string(sim_ns) + " ns left the runner's " + std::to_string(t) + " ns");
        }
        if (t < preroll_ns) ego.initialize(recorded_state(bag_ego, t, frame.period));
      }
      state = ego.read();
      const auto odometry = to_odometry(state, stamp);
      if (t == 0) {
        // psim's one /initialpose3d: the start pose, with the covariance psim records.
        geometry_msgs::msg::PoseWithCovarianceStamped initial;
        initial.header = odometry.header;
        initial.pose.pose = odometry.pose.pose;
        initial.pose.covariance[0] = initial.pose.covariance[7] = 1.0;
        initial.pose.covariance[14] = initial.pose.covariance[21] = initial.pose.covariance[28] = 0.01;
        initial.pose.covariance[35] = 0.2;
        output.write(initial, TOPIC_INITIAL_POSE, t);
      }
      autoware_vehicle_msgs::msg::VelocityReport velocity;
      velocity.header.stamp = stamp;
      velocity.header.frame_id = "base_link";
      velocity.longitudinal_velocity = static_cast<float>(state.longitudinal_velocity);
      velocity.lateral_velocity = static_cast<float>(state.lateral_velocity);
      velocity.heading_rate = static_cast<float>(state.yaw_rate);
      AccelWithCovarianceStamped acceleration;
      acceleration.header.stamp = stamp;
      acceleration.header.frame_id = "base_link";
      acceleration.accel.accel.linear.x = state.longitudinal_acceleration;
      SteeringReport steering;
      steering.stamp = stamp;
      steering.steering_tire_angle = static_cast<float>(state.steering_angle);
      TurnIndicatorsReport turn;
      turn.stamp = stamp;
      turn.report = turn_report;
      output.write(velocity, TOPIC_VELOCITY_STATUS, t);
      hand(odometry, "nav_msgs/msg/Odometry", TOPIC_ODOMETRY, t);
      hand(acceleration, "geometry_msgs/msg/AccelWithCovarianceStamped", TOPIC_ACCELERATION, t);
      hand(steering, "autoware_vehicle_msgs/msg/SteeringReport", TOPIC_STEERING, t);
      hand(turn, "autoware_vehicle_msgs/msg/TurnIndicatorsReport", TOPIC_TURN_INDICATORS, t);
      output.write(entity_status(static_cast<double>(t) * 1e-9), TOPIC_ENTITY_STATUS, t);
      output.trace(
        "F", t, {state.x, state.y, state.z, state.yaw, state.longitudinal_velocity, state.lateral_velocity,
                 state.yaw_rate, state.longitudinal_acceleration, state.steering_angle});

      // 2. recorded signals and objects, stamped with this tick as psim's reproducer stamps them
      if (!reproducer) {
        for (const auto & message : recorded_signals->take_up_to(t)) hand_signals(message, t);
      }
      auto objects = recorded->at(t, state);
      if (!objects) {  // before the recording's first message: empty objects with an advancing stamp
        objects.emplace();
        objects->header.stamp = stamp;
        objects->header.frame_id = "map";
      }
      if (reproducer || !last_objects_stamp || objects->header.stamp != *last_objects_stamp) {
        last_objects_stamp = objects->header.stamp;
        objects->header.stamp = stamp;
        hand(*objects, "autoware_perception_msgs/msg/TrackedObjects", TOPIC_TRACKED_OBJECTS, t);
        output.trace("O", t, {static_cast<double>(objects->objects.size())});
      }
      if (reproducer) {
        if (const auto signals = reproducer->traffic_signals()) hand_signals(*signals, t);
      }
    }

    // 3. the policy
    const bool plan_due = planner.due(t), control_due = controller.due(t);
    if (plan_due || control_due) {
      const auto begin = std::chrono::steady_clock::now();
      const auto reply = policy.request(
        {{"kind", "tick"}, {"n", requests}, {"time_ns", timeline.ros_time(t)}, {"plan", plan_due},
         {"control", control_due}},
        "result", options.tick_timeout_s);
      if (reply.value("n", std::int64_t{-1}) != static_cast<std::int64_t>(requests)) {
        throw PolicyError("the policy answered another tick than " + std::to_string(requests));
      }
      ++requests;
      (plan_due ? plan_ms : control_ms)
        .push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
      // A policy may lack history while the recording still drives the ego; after that it must answer.
      const bool waiting = reply.value("waiting", false);
      if (waiting && t >= preroll_ns) throw PolicyError("the policy still lacks history after the preroll");
      const auto plan = reply.value("plan", nlohmann::json()), command = reply.value("control", nlohmann::json());
      if (plan.is_object() != (plan_due && !waiting) || command.is_object() != (control_due && !waiting)) {
        throw PolicyError("the policy's answer does not match what the tick asked for");
      }
      if (plan_due && !waiting) {
        ++plans;
        const auto trajectory = to_trajectory(plan, state.z, stamp);
        output.write(trajectory, TOPIC_PLANNER_TRAJECTORY, t);
        output.write(trajectory, TOPIC_TRAJECTORY, t);
        if (output.trace_enabled()) output.trace_hash("P", t, {fingerprint(trajectory)});
        TurnIndicatorsCommand turn;
        turn.stamp = stamp;
        turn.command = plan.value("turn_indicator", std::uint8_t{TurnIndicatorsCommand::NO_COMMAND});
        output.write(turn, TOPIC_TURN_INDICATORS_COMMAND, t);
        if (turn.command != TurnIndicatorsCommand::NO_COMMAND) {
          turn_report = turn.command;
          ego.set_turn_indicator(turn_report);
        }
      }
      if (control_due && !waiting) {
        ++controls;
        const ControlCommand applied{number(command, "acceleration"), number(command, "steering_tire_angle")};
        ego.apply(applied);
        Control message;
        message.stamp = message.control_time = message.lateral.stamp = message.longitudinal.stamp = stamp;
        message.lateral.steering_tire_angle = static_cast<float>(applied.steering_angle);
        message.longitudinal.velocity = static_cast<float>(number(command, "velocity"));
        message.longitudinal.acceleration = static_cast<float>(applied.acceleration);
        message.longitudinal.is_defined_acceleration = true;
        output.write(message, TOPIC_CONTROL, t);
        output.trace("C", t, {applied.acceleration, applied.steering_angle});
      }
    }

    if (t >= max_sim_ns) {
      end = "time limit " + std::to_string(max_sim_s) + " s";
      write_junit(
        osc.string(), junit_dir,
        common::junit::Error(
          "Timeout", "The simulation time reached the lockstep runner's limit (" + std::to_string(max_sim_s) + " s)."));
      exit_code = TIMEOUT;
      break;
    }
  }
  policy.bye();

  deactivate();
  if (!fs::exists(junit_dir / "result.junit.xml")) {
    write_junit(osc.string(), junit_dir, common::junit::Error("lockstep_policy_runner", "the run left no result: " + end));
  }
  output.finish();
  const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_begin).count();
  std::cout << "end: " << end << " at sim " << static_cast<double>(t) * 1e-9 << " s, wall " << wall_s << " s\n"
            << "frames " << frames << ", plans " << plans << ", controls " << controls << "\n"
            << "max |SSv2 time - runner clock| " << max_drift_ns << " ns\n"
            << "ego at end: (" << state.x << ", " << state.y << ") yaw " << state.yaw << " v "
            << state.longitudinal_velocity << "\n"
            << "policy round trip [ms] p50/p95: with a plan " << percentile(plan_ms, 0.5) << "/"
            << percentile(plan_ms, 0.95) << ", control only " << percentile(control_ms, 0.5) << "/"
            << percentile(control_ms, 0.95) << "\n"
            << timings.report() << " mcap write " << output.write_timing() << std::endl;
  return exit_code;
}
}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  try {
    options = parse(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "lockstep_policy_runner: " << error.what() << std::endl;
    return ERROR;
  }
  // No global ROS arguments: each node gets only its own parameter files.
  rclcpp::init(1, argv);
  int code = ERROR;
  const auto fail = [&](const char * type, const std::exception & error) {
    std::cerr << "lockstep_policy_runner: " << error.what() << std::endl;
    try {
      write_junit(
        (fs::path(options.out) / "scenario.xosc").string(), fs::path(options.out) / "scenario_test_runner",
        common::junit::Error(type, error.what()));
    } catch (const std::exception & nested) {
      std::cerr << "lockstep_policy_runner: no JUnit written: " << nested.what() << std::endl;
    }
  };
  try {
    code = run(options);
  } catch (const PolicyError & error) {
    fail("Policy", error);
  } catch (const std::exception & error) {
    fail("lockstep_policy_runner", error);
  }
  rclcpp::shutdown();
  return code;
}
