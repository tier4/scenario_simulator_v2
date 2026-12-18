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

// The lockstep closed loop: the headless SSv2 (scenario and ego vehicle model), the recorded
// objects, the ML planner and the MPC / PID controllers, called in a fixed order by one thread on
// an integer-nanosecond clock the runner owns. No ROS time source, executor, timer or wait.
//
// Each part runs on the ticks its Schedule is due (period and offset in ns). The base tick is the
// GCD of the periods; the loop jumps from one due tick to the next, which visits the same ticks
// without stepping through the empty ones. On a tick, in this order:
//   1. SSv2 frame: Interpreter::step() integrates the ego over the last frame with the command it
//      holds, evaluates the storyboard, and the ego is read back
//   2. recorded objects (the latest one, handed to the planner when it is new) and map_based_prediction
//      on each new one (the PredictedObjects the modifier, the selector and control read)
//   3. ML planner: buffer -> inputs -> inference -> postprocess (acados); its candidates, when there
//      are any, go through the trajectory modifier (plugins per candidate) and the trajectory selector
//      (filters -> ranker -> adapter), whose trajectory is /planning/trajectory; the selector's
//      fallback timer runs when no candidate came for its period
//   3a. (--safety-planner on, before 3 in a tick) the safety planner every 100 ms; its Normal / Cautious
//      candidates go to the selector's backup input (buffered, and selected at once in the backup
//      trigger mode). Without it the selector has the ML planner's candidates only
//   4. MPC / PID on the latest trajectory the selector made available (planner->control delay); its
//      predicted trajectory goes to control_validator and to MPPI
//   5. vehicle_cmd_gate on each command (the controller's; in an emergency also the emergency stop
//      operator's, on the frame ticks) -> the ego, for the next step; control_validator on its output
//   6. the system side every 100 ms: diag graph (the selector's and control_validator's diagnostics)
//      -> mrm_handler -> /api/fail_safe/mrm_state
//
//   lockstep_runner --osc <scenario.xosc> --section <section.json> --out <dir>
//     --config <autoware_launch config dir> --vehicle-info <vehicle_info.param.yaml>
//     --simulator-model <simulator_model.param.yaml> --model-dir <folder with the ONNX + metadata.json>
//     [--route <route.json>]  (default: route.json next to section.json)
//     [--planner-param <ml_planner.param.yaml>]  (default: <config>/planning/neural_net_planner/...)
//     [--frame-period-ns N] [--objects-period-ns N] [--planner-period-ns N] [--control-period-ns N]
//     [--planner-offset-ns N] [--control-offset-ns N] [--planner-to-control-delay-ns N]
//     [--max-sim-s S] [--preroll-s S] [--trace <file>] [--test-signals green|unknown]
//     [--objects replayer|reproducer]  (default replayer; reproducer: SSS's position-based replay, objects and
//       signals every frame, as section.json's perception_mode says)
//     [--test-disable-mppi 1]  (test only: mppi_optimizer.enabled false in the modifier)
//     [--test-hold-pause-until S]  (test only: once the gate has paused, keep it paused until scenario time S)
//     [--test-planner-queue all]  (test only: hand the planner every message since its last cycle, not the newest)
//     [--safety-planner on|off]  (default off; on: autoware_safety_planner as the backup generator, see 3a)
//     [--safety-planner-offset-ns N]  (its 10 Hz timer's phase; default 0, before the ML planner in a tick)
//     [--test-planner-signals <file>]  (test only: the planner gets psim's recorded traffic signals, in log order
//       with the empty arrays, from tools' psim_signals.py output, instead of the bag's)
//     (--test-signals replaces the recorded signals with every light of the map in that color)
//
// Preroll: for the frames before replay_ego_duration (section.json, as sim.sh hands SSv2; not the
// xosc's replayEgoDuration) the ego is written from the recording after each step, as SSv2's
// EgoBagReplayer does; the first frame after it is the first of the closed loop.
//
// Writes <out>/scenario/ (a rosbag2 mcap folder with the topic names psim records, log time =
// epoch + scenario time), <out>/scenario_test_runner/result.junit.xml, <out>/scenario.xosc and the
// trace (one line per event, values in %a, for comparing runs bit for bit).
// Exit code: 0 Pass, 1 Failure (the scenario's exitFailure), 2 Error, 3 Timeout.

#include "ego_adapter.hpp"
#include "param_io.hpp"
#include "planning.hpp"
#ifdef LR_SAFETY_PLANNER
#include "safety_planner_stage.hpp"
#endif
#include <lockstep_runner/control.hpp>
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
#include <lockstep_runner/map.hpp>
#include <lockstep_runner/prediction.hpp>
#endif
#include <regex>
#ifndef LOCKSTEP_RUNNER_WITH_REPLAYER
#include "null_objects.hpp"
#endif

#include <autoware/ml_planner/ml_planner_core.hpp>
#include <autoware/ml_planner/preprocessing/preprocessing_utils.hpp>
#include <autoware/ml_planner/utils/model_metadata.hpp>
#include <autoware/ml_planner/utils/object_remap.hpp>
#include <autoware/ml_planner/utils/utils.hpp>
#include <autoware/trajectory_follower_base/input_data.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>

#include "lockstep_runner/control_compat.hpp"
#include "lockstep_runner/ros_compat.hpp"
#include <get_parameter/get_parameter.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lockstep_runner/seams.hpp>
#include <nlohmann/json.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <openscenario_interpreter/openscenario_interpreter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <traffic_simulator/utils/junit5.hpp>

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <traffic_simulator_msgs/msg/entity_status_with_trajectory_array.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <future>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{
using lockstep_runner::ControlCommand;
using lockstep_runner::EgoState;
using lockstep_runner::Nanoseconds;
using lockstep_runner::Schedule;
using lockstep_runner::Timeline;
using openscenario_interpreter::Interpreter;
namespace control = autoware::motion::control;
namespace headless = openscenario_interpreter::headless;
namespace fs = std::filesystem;

using autoware_adapi_v1_msgs::msg::MrmState;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_control_msgs::msg::Control;
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using autoware_vehicle_msgs::msg::SteeringReport;
using autoware_vehicle_msgs::msg::TurnIndicatorsCommand;
using autoware_vehicle_msgs::msg::TurnIndicatorsReport;
using geometry_msgs::msg::AccelWithCovarianceStamped;
using nav_msgs::msg::Odometry;

// Topic names as psim records them, so the tools that read a psim bag read this one.
constexpr const char * TOPIC_ODOMETRY = "/localization/kinematic_state";
constexpr const char * TOPIC_ACCELERATION = "/localization/acceleration";
constexpr const char * TOPIC_STEERING = "/vehicle/status/steering_status";
constexpr const char * TOPIC_TURN_INDICATORS = "/vehicle/status/turn_indicators_status";
constexpr const char * TOPIC_VELOCITY_STATUS = "/vehicle/status/velocity_status";
// psim records one /initialpose3d (the ego's start pose, frame map) and no /initialpose.
constexpr const char * TOPIC_INITIAL_POSE = "/initialpose3d";
constexpr const char * TOPIC_ENTITY_STATUS = "/simulation/entity/status";
constexpr const char * TOPIC_TRACKED_OBJECTS = "/perception/object_recognition/tracking/objects";
constexpr const char * TOPIC_TRAFFIC_SIGNALS = "/perception/traffic_light_recognition/traffic_signals";
constexpr const char * TOPIC_ROUTE = "/planning/mission_planning/route";
constexpr const char * TOPIC_PLANNER_TRAJECTORY =
  "/planning/trajectory_generator/neural_network_based_planner/ml_planner_node/output/trajectory";
constexpr const char * TOPIC_RAW_TRAJECTORY =
  "/planning/trajectory_generator/neural_network_based_planner/ml_planner_node/debug/optimization/"
  "raw_trajectory";
constexpr const char * TOPIC_TRAJECTORY = "/planning/trajectory";
constexpr const char * TOPIC_TURN_INDICATORS_COMMAND = "/planning/turn_indicators_cmd";
constexpr const char * TOPIC_CONTROL = "/control/command/control_cmd";
constexpr const char * TOPIC_PREDICTED_OBJECTS = "/perception/object_recognition/objects";
constexpr const char * TOPIC_PLANNER_CANDIDATES = "/planning/generator/diffusion_planner/candidate_trajectories";
constexpr const char * TOPIC_MODIFIED_CANDIDATES = "/planning/generator/candidate_trajectories";
// The safety planner's output (diffusion_planner.launch.xml's output_candidate_trajectories for it).
constexpr const char * TOPIC_BACKUP_CANDIDATES = "/planning/generator/minimum_rule_based/candidate_trajectories";
constexpr const char * TOPIC_DIAGNOSTICS = "/diagnostics";
constexpr const char * TOPIC_MRM_STATE = "/api/fail_safe/mrm_state";
constexpr const char * TOPIC_SYSTEM_MRM_STATE = "/system/fail_safe/mrm_state";
constexpr const char * TOPIC_EMERGENCY_CONTROL = "/system/emergency/control_cmd";
constexpr const char * TOPIC_CONTROLLER_COMMAND = "/control/trajectory_follower/control_cmd";
constexpr const char * TOPIC_MPC_PREDICTED = "/control/trajectory_follower/lateral/predicted_trajectory";
// The system side's timers (diag aggregator and mrm_handler, 10 Hz in psim).
constexpr Nanoseconds SYSTEM_PERIOD_NS = 100'000'000;
// The emergency stop operator's timer (30 Hz, psim's /system/emergency/control_cmd every 33.3 ms).
constexpr Nanoseconds EMERGENCY_OPERATOR_PERIOD_NS = 33'333'333;
// How long before t=0 the controller's node is built (at least 0.1 s, see the follower).
constexpr Nanoseconds CONTROLLER_LEAD_NS = 1'000'000'000;

constexpr const char * EGO_NAME = "ego";
// SSv2's simulation time and the runner's clock may differ by the rounding of its double sum.
constexpr Nanoseconds MAX_CLOCK_DRIFT_NS = 1000;

struct Options
{
  std::string osc, section, route, out, config, vehicle_info, simulator_model, model_dir,
    planner_param, trace;
  Nanoseconds frame_period_ns = 33'333'333;  // psim's SSv2 runs at 30 Hz, which is no integer ns
  std::optional<Nanoseconds> objects_period_ns;  // default: the frame period
  std::optional<Nanoseconds> planner_period_ns;  // default: planning_frequency_hz of the param file
  std::optional<Nanoseconds> control_period_ns;  // default: ctrl_period of the param file
  Nanoseconds planner_offset_ns = 0;
  Nanoseconds control_offset_ns = 0;
  Nanoseconds planner_to_control_delay_ns = 0;
  std::optional<double> max_sim_s;  // default: replay_ego_duration + horizon_s + 15 s
  std::optional<double> preroll_s;  // default: replay_ego_duration of section.json
  // Test only: hand the planner every traffic light of the map as "green" or "unknown" at each frame,
  // instead of the recorded signals. Empty (default): the recorded signals.
  std::string test_signals;
  // Test only: run the modifier with mppi_optimizer.enabled false (to tell MPPI's nondeterminism from
  // the rest). Default: as psim (enabled).
  bool test_disable_mppi = false;
  std::optional<double> test_hold_pause_until_s;
  bool test_planner_queue_all = false;
  std::string test_planner_signals;
  std::string objects_mode = "replayer";  // replayer | reproducer (section.json's perception_mode)
  std::string mcap_profile = "full";      // full | eval
  std::string map_cache_dir;
  bool no_trace = false;
  // The backup generator (diffusion_planner.launch.xml's enable_safety_planner). Off by default, so that
  // the runs without it stay as they were.
  bool safety_planner = false;
  Nanoseconds safety_planner_offset_ns = 0;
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
    if (i + 1 >= argc) {
      throw std::runtime_error("no value for " + arg);
    }
    const std::string value = argv[++i];
    if (arg == "--osc") o.osc = value;
    else if (arg == "--section") o.section = value;
    else if (arg == "--route") o.route = value;
    else if (arg == "--out") o.out = value;
    else if (arg == "--config") o.config = value;
    else if (arg == "--vehicle-info") o.vehicle_info = value;
    else if (arg == "--simulator-model") o.simulator_model = value;
    else if (arg == "--model-dir") o.model_dir = value;
    else if (arg == "--planner-param") o.planner_param = value;
    else if (arg == "--trace") o.trace = value;
    else if (arg == "--frame-period-ns") o.frame_period_ns = std::stoll(value);
    else if (arg == "--objects-period-ns") o.objects_period_ns = std::stoll(value);
    else if (arg == "--planner-period-ns") o.planner_period_ns = std::stoll(value);
    else if (arg == "--control-period-ns") o.control_period_ns = std::stoll(value);
    else if (arg == "--planner-offset-ns") o.planner_offset_ns = std::stoll(value);
    else if (arg == "--control-offset-ns") o.control_offset_ns = std::stoll(value);
    else if (arg == "--planner-to-control-delay-ns") o.planner_to_control_delay_ns = std::stoll(value);
    else if (arg == "--max-sim-s") o.max_sim_s = std::stod(value);
    else if (arg == "--preroll-s") o.preroll_s = std::stod(value);
    else if (arg == "--test-signals") o.test_signals = value;
    else if (arg == "--test-disable-mppi") o.test_disable_mppi = value == "1" || value == "true";
    else if (arg == "--test-hold-pause-until") o.test_hold_pause_until_s = std::stod(value);
    else if (arg == "--test-planner-queue") o.test_planner_queue_all = value == "all";
    else if (arg == "--test-planner-signals") o.test_planner_signals = value;
    else if (arg == "--objects") o.objects_mode = value;
    else if (arg == "--mcap-profile") o.mcap_profile = value;
    else if (arg == "--map-cache-dir") o.map_cache_dir = value;
    else if (arg == "--safety-planner") {
      if (value != "on" && value != "off") throw std::runtime_error("--safety-planner takes on or off");
      o.safety_planner = value == "on";
    }
    else if (arg == "--safety-planner-offset-ns") o.safety_planner_offset_ns = std::stoll(value);
    else throw std::runtime_error("unknown option " + arg);
  }
  for (const auto & [name, value] :
       {std::pair<const char *, const std::string &>{"--osc", o.osc}, {"--section", o.section},
        {"--out", o.out}, {"--config", o.config}, {"--vehicle-info", o.vehicle_info},
        {"--simulator-model", o.simulator_model}, {"--model-dir", o.model_dir}}) {
    if (value.empty()) {
      throw std::runtime_error(std::string(name) + " is required");
    }
  }
  if (o.route.empty()) {
    o.route = (fs::path(o.section).parent_path() / "route.json").string();
  }
  if (o.planner_param.empty()) {
    o.planner_param = o.config + "/planning/neural_net_planner/ml_planner.param.yaml";
  }
  if (o.objects_mode != "replayer" && o.objects_mode != "reproducer") {
    throw std::runtime_error("--objects takes replayer or reproducer");
  }
  if (!o.test_signals.empty() && o.test_signals != "green" && o.test_signals != "unknown") {
    throw std::runtime_error("--test-signals takes green or unknown");
  }
  if (o.mcap_profile != "full" && o.mcap_profile != "eval") {
    throw std::runtime_error("--mcap-profile takes full or eval");
  }
#ifndef LR_SAFETY_PLANNER
  if (o.safety_planner) {
    throw std::runtime_error("--safety-planner on: this runner was built without the safety planner (see CMake's \"safety planner=\" line)");
  }
#endif
  if (!o.no_trace && o.trace.empty()) {
    o.trace = (fs::path(o.out) / "lockstep_trace.txt").string();
  }
  return o;
}

nlohmann::json read_json(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot read " + path);
  }
  return nlohmann::json::parse(file);
}

// route.json as psim's set_route.py dumps it from the recording (the route in force at the
// switch), as the LaneletRoute the mission planner publishes once set_lanelet_route takes it.
LaneletRoute read_route(const std::string & path, const builtin_interfaces::msg::Time & stamp)
{
  const auto json = read_json(path);
  LaneletRoute route;
  route.header.frame_id = "map";
  route.header.stamp = stamp;
  const auto & goal = json.at("goal");
  route.goal_pose.position.x = goal.at("position").at(0);
  route.goal_pose.position.y = goal.at("position").at(1);
  route.goal_pose.position.z = goal.at("position").at(2);
  route.goal_pose.orientation.x = goal.at("orientation").at(0);
  route.goal_pose.orientation.y = goal.at("orientation").at(1);
  route.goal_pose.orientation.z = goal.at("orientation").at(2);
  route.goal_pose.orientation.w = goal.at("orientation").at(3);
  for (const auto & s : json.at("segments")) {
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = s.at("preferred").at("id");
    segment.preferred_primitive.primitive_type = s.at("preferred").at("type");
    for (const auto & p : s.at("primitives")) {
      autoware_planning_msgs::msg::LaneletPrimitive primitive;
      primitive.id = p.at("id");
      primitive.primitive_type = p.at("type");
      segment.primitives.push_back(primitive);
    }
    route.segments.push_back(segment);
  }
  return route;
}

// Test signals: every traffic light of the map with one bulb of that color.
TrafficLightGroupArray test_signals(const std::string & kind, const builtin_interfaces::msg::Time & stamp)
{
  using autoware_perception_msgs::msg::TrafficLightElement;
  TrafficLightGroupArray array;
  array.stamp = stamp;
  // The scenario declares no lights, so SSv2 knows none: take every traffic-light regulatory element
  // of the map (its id is the group id Autoware publishes).
  for (const auto & element_ptr : headless::laneletMap()->regulatoryElementLayer) {
    if (!std::dynamic_pointer_cast<const lanelet::TrafficLight>(element_ptr)) continue;
    autoware_perception_msgs::msg::TrafficLightGroup message;
    message.traffic_light_group_id = element_ptr->id();
    TrafficLightElement element;
    element.color = kind == "green" ? TrafficLightElement::GREEN : TrafficLightElement::UNKNOWN;
    element.shape = TrafficLightElement::CIRCLE;
    element.status = TrafficLightElement::SOLID_ON;
    element.confidence = 1.0f;
    message.elements.push_back(element);
    array.traffic_light_groups.push_back(message);
  }
  return array;
}

// The lanelet2 map of the scenario: <RoadNetwork><LogicFile filepath="<map folder>"/>, whose
// lanelet2_map.osm map_loader loads (psim's launch passes the folder as map_path).
std::string scenario_lanelet2_map(const std::string & osc_path)
{
  std::ifstream file(osc_path);
  const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  std::smatch match;
  if (!std::regex_search(text, match, std::regex(R"re(<LogicFile[^>]*filepath\s*=\s*"([^"]+)")re"))) {
    throw std::runtime_error("no LogicFile in " + osc_path);
  }
  fs::path folder = match[1].str();
  if (folder.is_relative()) folder = fs::path(osc_path).parent_path() / folder;
  return (fs::is_directory(folder) ? folder / "lanelet2_map.osm" : folder).string();
}

builtin_interfaces::msg::Time to_stamp(Nanoseconds ros_time_ns)
{
  return rclcpp::Time(ros_time_ns, RCL_ROS_TIME);
}

// Test only: psim's traffic signals as psim_signals.py writes them, one message per line:
// <log scenario ns> <stamp scenario ns> <groups> {<id> <elements> {<color> <shape> <status> <confidence>}}.
std::vector<std::pair<Nanoseconds, TrafficLightGroupArray>> read_planner_signals(
  const std::string & path, const std::function<builtin_interfaces::msg::Time(Nanoseconds)> & stamp_of)
{
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read " + path);
  std::vector<std::pair<Nanoseconds, TrafficLightGroupArray>> out;
  std::string line;
  while (std::getline(file, line)) {
    std::istringstream in(line);
    Nanoseconds at = 0, stamp = 0;
    size_t groups = 0;
    if (!(in >> at >> stamp >> groups)) continue;
    TrafficLightGroupArray message;
    message.stamp = stamp_of(stamp);
    for (size_t g = 0; g < groups; ++g) {
      autoware_perception_msgs::msg::TrafficLightGroup group;
      size_t elements = 0;
      in >> group.traffic_light_group_id >> elements;
      for (size_t e = 0; e < elements; ++e) {
        autoware_perception_msgs::msg::TrafficLightElement element;
        int color = 0, shape = 0, status = 0;
        in >> color >> shape >> status >> element.confidence;
        element.color = static_cast<uint8_t>(color);
        element.shape = static_cast<uint8_t>(shape);
        element.status = static_cast<uint8_t>(status);
        group.elements.push_back(element);
      }
      message.traffic_light_groups.push_back(group);
    }
    if (!in) throw std::runtime_error("bad line in " + path + ": " + line);
    out.emplace_back(at, std::move(message));
  }
  return out;
}

Nanoseconds next_due(const Schedule & s, Nanoseconds after)
{
  if (after < s.offset) return s.offset;
  return s.offset + ((after - s.offset) / s.period + 1) * s.period;
}

// FNV-1a over the CDR bytes of a message: a fingerprint for the trace.
template <typename Message>
std::uint64_t fingerprint(const Message & message)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Message>().serialize_message(&message, &serialized);
  const auto & buffer = serialized.get_rcl_serialized_message();
  std::uint64_t hash = 1469598103934665603ULL;
  for (size_t i = 0; i < buffer.buffer_length; ++i) {
    hash = (hash ^ buffer.buffer[i]) * 1099511628211ULL;
  }
  return hash;
}

// The MPC lateral and PID longitudinal controllers of the trajectory follower node, on a node
// that is never spun. One run() is one Controller::callbackTimerControl.
class TrajectoryFollower
{
public:
  TrajectoryFollower(const std::vector<std::string> & param_files, Nanoseconds now_ns)
  // Intra-process, so that PredictedTrajectoryTap gets the MPC's predicted trajectory without DDS.
  : node_(lockstep_runner::make_component_node("controller", param_files, now_ns, true))
  {
    // Declared by the trajectory follower node before it builds the controllers, which read them.
    node_->declare_parameter<double>("ctrl_period");
    node_->declare_parameter<std::string>("trajectory_reference_mode", "spatial");
    controllers_ = std::make_unique<lockstep_runner::compat::ControlPair>(*node_);
  }

  std::optional<Control> run(Nanoseconds now_ns, const control::trajectory_follower::InputData & input)
  {
    lockstep_runner::set_node_time(*node_, now_ns);
    const auto stamp = node_->now();
    const auto outputs = controllers_->run(input, stamp);
    if (!outputs) {
      return std::nullopt;
    }
    Control command;
    command.stamp = stamp;
    command.lateral = outputs->lateral.control_cmd;
    command.longitudinal = outputs->longitudinal.control_cmd;
    return command;
  }

  rclcpp::Node & node() { return *node_; }

  std::string reference_mode() const
  {
    return node_->get_parameter("trajectory_reference_mode").as_string();
  }

  // Whether the node was handed a parameter of that name at all (declared or not).
  bool has_override(const std::string & name) const
  {
    return node_->get_node_parameters_interface()->get_parameter_overrides().count(name) > 0;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<lockstep_runner::compat::ControlPair> controllers_;
};

// The output of the run: the rosbag2 folder, and the trace.
class Output
{
public:
  Output(
    const fs::path & bag_folder, const std::string & trace_path, const Timeline & timeline,
    bool eval_only = false, bool trace_enabled = true)
  : timeline_(timeline), eval_only_(eval_only), trace_enabled_(trace_enabled)
  {
    if (fs::exists(bag_folder)) {
      throw std::runtime_error(bag_folder.string() + " exists already");
    }
    writer_.open(
      rosbag2_storage::StorageOptions{bag_folder.string(), "mcap"},
      rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
    if (trace_enabled_) {
      trace_.open(trace_path);
      if (!trace_) {
        throw std::runtime_error("cannot write " + trace_path);
      }
    }
    worker_thread_ = std::thread([this] { run_writer(); });
  }

  ~Output() { finish(); }

  void finish()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (finished_) return;
      finished_ = true;
    }
    cv_.notify_one();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

  bool trace_enabled() const { return trace_enabled_; }

  static bool is_eval_topic(const char * topic)
  {
    const std::string_view sv(topic);
    return sv == TOPIC_ODOMETRY || sv == TOPIC_ACCELERATION || sv == TOPIC_TRACKED_OBJECTS ||
           sv == TOPIC_TRAFFIC_SIGNALS || sv == TOPIC_ROUTE || sv == TOPIC_PLANNER_TRAJECTORY ||
           sv == TOPIC_TRAJECTORY || sv == TOPIC_TURN_INDICATORS_COMMAND || sv == TOPIC_STEERING ||
           sv == TOPIC_TURN_INDICATORS || sv == TOPIC_MRM_STATE || sv == TOPIC_DIAGNOSTICS ||
           sv == TOPIC_ENTITY_STATUS || sv == TOPIC_BACKUP_CANDIDATES;
  }

  template <typename Message>
  void write(const Message & message, const char * topic, Nanoseconds scenario_t)
  {
    if (eval_only_ && !is_eval_topic(topic)) return;
    auto task = [this, message, topic, scenario_t] {
      const auto begin = std::chrono::steady_clock::now();
      writer_.write(message, topic, rclcpp::Time(timeline_.ros_time(scenario_t), RCL_ROS_TIME));
      write_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
      ++writes_;
    };
    if (held_) {
      held_output_.push_back(std::move(task));
      return;
    }
    std::lock_guard<std::mutex> lock(mtx_);
    write_queue_.push_back(std::move(task));
    cv_.notify_one();
  }

  // Wall time spent in write (serialization and the mcap writer), for the timing report.
  std::string write_timing() const { return std::to_string(write_ms_) + "/" + std::to_string(writes_); }

  // One line of the trace: a tag, the scenario time, then the values.
  void trace(const char * tag, Nanoseconds scenario_t, std::initializer_list<double> values)
  {
    if (!trace_enabled_) return;
    std::ostringstream line;
    line << tag << ' ' << scenario_t;
    char text[64];
    for (const double value : values) {
      std::snprintf(text, sizeof(text), " %a", value);
      line << text;
    }
    line << '\n';
    trace_line(line.str());
  }

  void trace_text(const char * tag, Nanoseconds scenario_t, const std::string & text)
  {
    if (!trace_enabled_) return;
    std::ostringstream line;
    line << tag << ' ' << scenario_t << ' ' << text << '\n';
    trace_line(line.str());
  }

  void trace_hash(const char * tag, Nanoseconds scenario_t, std::initializer_list<std::uint64_t> values)
  {
    if (!trace_enabled_) return;
    std::ostringstream line;
    line << tag << ' ' << scenario_t;
    for (const auto value : values) {
      line << ' ' << std::hex << value << std::dec;
    }
    line << '\n';
    trace_line(line.str());
  }

  // A place in the output for something that is computed later (the prediction, on its own
  // thread): trace lines and messages written after hold() wait in memory until release(first),
  // which writes first() and then them, in order. The output is then as if first() had been
  // written at hold(). One hold at a time.
  void hold()
  {
    if (held_) throw std::logic_error("Output::hold while held");
    held_ = true;
  }
  template <typename F>
  void release(F && first)
  {
    if (!held_) throw std::logic_error("Output::release without hold");
    held_ = false;
    first();
    auto held = std::move(held_output_);
    held_output_.clear();
    if (!held.empty()) {
      std::lock_guard<std::mutex> lock(mtx_);
      for (auto & task : held) write_queue_.push_back(std::move(task));
      cv_.notify_one();
    }
  }

private:
  Timeline timeline_;
  bool eval_only_;
  bool trace_enabled_;
  rosbag2_cpp::Writer writer_;
  std::ofstream trace_;
  double write_ms_ = 0.0;
  size_t writes_ = 0;
  bool held_ = false;
  std::vector<std::function<void()>> held_output_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<std::function<void()>> write_queue_;
  bool finished_ = false;
  std::thread worker_thread_;

  void run_writer()
  {
    for (;;) {
      std::function<void()> task;
      {
        std::unique_lock<std::mutex> lock(mtx_);
        cv_.wait(lock, [this] { return finished_ || !write_queue_.empty(); });
        if (write_queue_.empty()) {
          if (finished_) break;
          continue;
        }
        task = std::move(write_queue_.front());
        write_queue_.pop_front();
      }
      task();
    }
  }

  void trace_line(std::string line)
  {
    if (!trace_enabled_) return;
    if (held_) {
      held_output_.push_back([this, line = std::move(line)] { trace_ << line; });
    } else {
      std::lock_guard<std::mutex> lock(mtx_);
      write_queue_.push_back([this, line = std::move(line)] { trace_ << line; });
      cv_.notify_one();
    }
  }
};

Odometry to_odometry(const EgoState & ego, const builtin_interfaces::msg::Time & stamp)
{
  Odometry odometry;
  odometry.header.stamp = stamp;
  odometry.header.frame_id = "map";
  odometry.child_frame_id = "base_link";
  odometry.pose.pose.position.x = ego.x;
  odometry.pose.pose.position.y = ego.y;
  odometry.pose.pose.position.z = ego.z;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, ego.yaw);
  odometry.pose.pose.orientation.x = q.x();
  odometry.pose.pose.orientation.y = q.y();
  odometry.pose.pose.orientation.z = q.z();
  odometry.pose.pose.orientation.w = q.w();
  odometry.twist.twist.linear.x = ego.longitudinal_velocity;
  odometry.twist.twist.linear.y = ego.lateral_velocity;
  odometry.twist.twist.angular.z = ego.yaw_rate;
  return odometry;
}

traffic_simulator_msgs::msg::EntityStatusWithTrajectoryArray entity_status(double scenario_s)
{
  traffic_simulator_msgs::msg::EntityStatusWithTrajectoryArray array;
  for (const auto & entity : headless::entityStates()) {
    traffic_simulator_msgs::msg::EntityStatusWithTrajectory status;
    status.time = scenario_s;
    status.name = entity.name;
    status.status.type.type = entity.type;
    status.status.subtype.value = entity.subtype;
    status.status.time = scenario_s;
    status.status.name = entity.name;
    status.status.bounding_box = entity.bounding_box;
    status.status.action_status.current_action = entity.action;
    status.status.action_status.twist = entity.twist;
    status.status.action_status.accel = entity.accel;
    status.status.pose = entity.pose;
    status.status.lanelet_pose_valid = false;
    array.data.push_back(status);
  }
  return array;
}

// result.junit.xml for an end the interpreter does not report itself (the runner's time limit or
// its own error), named as Interpreter::set<>() names it.
void write_junit(const std::string & osc_path, const fs::path & directory, const common::junit::Error & error)
{
  common::JUnit5 results;
  results.name = fs::path(osc_path).parent_path().parent_path().string();
  const auto suite = fs::path(osc_path).parent_path().filename().string();
  const auto name = fs::path(osc_path).stem().string();
  results.testsuite(suite).testcase(name).error.push_back(error);
  fs::create_directories(directory);
  results.write_to((directory / "result.junit.xml").c_str(), "  ");
}

std::string thread_names()
{
  std::vector<std::string> names;
  for (const auto & task : fs::directory_iterator("/proc/self/task")) {
    std::ifstream comm(task.path() / "comm");
    std::string name;
    std::getline(comm, name);
    names.push_back(name);
  }
  std::sort(names.begin(), names.end());
  std::ostringstream text;
  text << names.size() << ":";
  for (const auto & name : names) text << ' ' << name;
  return text.str();
}

double percentile(std::vector<double> values, double q)
{
  if (values.empty()) return std::nan("");
  std::sort(values.begin(), values.end());
  return values[static_cast<size_t>(q * static_cast<double>(values.size() - 1))];
}

// Wall time per part, for finding what is slow (not part of the result).
struct Timings
{
  std::map<std::string, std::pair<double, size_t>> parts;  // name -> (total ms, calls)
  std::vector<std::pair<std::string, double>> phases;      // initialization, in order (s)
  std::chrono::steady_clock::time_point phase_begin = std::chrono::steady_clock::now();
  void phase(const std::string & name)
  {
    const auto now = std::chrono::steady_clock::now();
    phases.emplace_back(name, std::chrono::duration<double>(now - phase_begin).count());
    phase_begin = now;
  }
  template <typename F>
  auto timed(const std::string & name, F && f)
  {
    const auto begin = std::chrono::steady_clock::now();
    struct Add
    {
      Timings & t;
      const std::string & name;
      std::chrono::steady_clock::time_point begin;
      ~Add()
      {
        auto & e = t.parts[name];
        e.first += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        ++e.second;
      }
    } add{*this, name, begin};
    return f();
  }
  std::string report() const
  {
    std::ostringstream text;
    text << "wall, initialization [s]:";
    for (const auto & [name, s] : phases) text << ' ' << name << ' ' << s;
    text << "\nwall, loop [total ms / calls]:";
    for (const auto & [name, e] : parts) text << ' ' << name << ' ' << e.first << '/' << e.second;
    return text.str();
  }
};

enum Exit { PASS = 0, FAILURE = 1, ERROR = 2, TIMEOUT = 3 };

int run(const Options & options)
{
  const auto wall_begin = std::chrono::steady_clock::now();
  Timings timings;
  const fs::path out(options.out);
  fs::create_directories(out);
  const fs::path junit_dir = out / "scenario_test_runner";
  fs::create_directories(junit_dir);
  // The scenario runs from the output folder, as psim runs it from its stage folder: the JUnit
  // suite is named after the folder the xosc is in.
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
  const double horizon_s = section.value("horizon_s", 0.0);
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  // replayer: the recorded objects by time (SSS's default). reproducer: by the ego's position (SSS's
  // replay_use_position_based), objects and signals every frame.
  lockstep_runner::Reproducer * reproducer = nullptr;
  std::unique_ptr<lockstep_runner::RecordedObjects> recorded;
  if (options.objects_mode == "reproducer") {
    auto made = lockstep_runner::make_reproducer(replay);
    reproducer = made.get();
    recorded = std::move(made);
  } else {
    recorded = lockstep_runner::make_replayer(replay);
  }
  const char * objects_source = reproducer ? "reproducer (by the ego's position)" : "replayer";
  // The recorded ego, for the preroll.
  auto recorded_ego = lockstep_runner::make_recorded_ego(replay);
  const bool bag_has_steering = recorded_ego->has_steering();
  const auto bag_ego = [&](Nanoseconds scenario_t) { return recorded_ego->at(scenario_t); };
  // The recorded traffic signals: every message up to t not handed over yet, stamped with t.
  auto recorded_signals = lockstep_runner::make_recorded_traffic_signals(replay);
  const auto bag_signals = [&](Nanoseconds scenario_t) { return recorded_signals->take_up_to(scenario_t); };
#else
  if (options.objects_mode != "replayer") {
    throw std::runtime_error("--objects reproducer needs the replayer (built without it)");
  }
  lockstep_runner::RecordedObjects * const reproducer = nullptr;
  auto recorded = lockstep_runner::make_null_replayer(replay);
  const char * objects_source = "none (null replayer: empty TrackedObjects)";
  const bool bag_has_steering = false;
  const auto bag_ego = [](Nanoseconds) -> std::optional<EgoState> { return std::nullopt; };
  const auto bag_signals = [](Nanoseconds) { return std::vector<TrafficLightGroupArray>{}; };
#endif
  const Timeline timeline{recorded->epoch()};

  const auto vehicle_info = lockstep_runner::read_vehicle_info(lockstep_runner::load_param_map(options.vehicle_info));
  auto planner_params = lockstep_runner::read_planner_params(lockstep_runner::load_param_map(options.planner_param));
  // As sim.sh's `ros2 param set model.base_model_directory` does.
  planner_params.base_model_directory = options.model_dir;
  const bool remap_unsupported_objects = lockstep_runner::param_or<bool>(
    lockstep_runner::load_param_map(options.planner_param), "remap_unsupported_objects_to_pedestrian", false);

  const std::string control_dir = options.config + "/control";
  const std::vector<std::string> control_param_files{
    control_dir + "/common/nearest_search.param.yaml",
    control_dir + "/trajectory_follower/trajectory_follower_node.param.yaml",
    control_dir + "/trajectory_follower/longitudinal/pid.param.yaml",
    control_dir + "/trajectory_follower/lateral/mpc.param.yaml", options.vehicle_info};

  const Schedule frame{options.frame_period_ns, 0};
  const Schedule objects{options.objects_period_ns.value_or(options.frame_period_ns), 0};
  if (reproducer && objects.period != frame.period) {
    throw std::runtime_error("--objects reproducer hands the objects every frame: --objects-period-ns must be the frame period");
  }
  const Schedule planner{
    options.planner_period_ns.value_or(
      static_cast<Nanoseconds>(std::llround(1e9 / planner_params.planning_frequency_hz))),
    options.planner_offset_ns};
  const Schedule controller{
    options.control_period_ns.value_or(static_cast<Nanoseconds>(std::llround(
      lockstep_runner::required<double>(lockstep_runner::load_param_map(control_param_files[1]), "ctrl_period") *
      1e9))),
    options.control_offset_ns};
  const double max_sim_s = options.max_sim_s.value_or(replay.replay_ego_duration + horizon_s + 15.0);
  const Nanoseconds max_sim_ns = static_cast<Nanoseconds>(std::llround(max_sim_s * 1e9));
  // The replayer reads the bag as far as it is asked: read the whole window now, not in the loop.
  // (The reproducer moves its playhead with each call, and reads the bag when it is made.)
  if (!reproducer) recorded->at(max_sim_ns, EgoState{});
  Nanoseconds preroll_ns =
    static_cast<Nanoseconds>(std::llround(options.preroll_s.value_or(replay.replay_ego_duration) * 1e9));
#ifndef LOCKSTEP_RUNNER_WITH_REPLAYER
  if (preroll_ns > 0) {
    std::cout << "preroll skipped: built without the replayer (no recorded ego)" << std::endl;
    preroll_ns = 0;
  }
#endif
  if (preroll_ns > 0 && !bag_has_steering) {
    // SSv2 then derives the steering from the yaw rate (syncYawSteer), which the runner does not.
    throw std::runtime_error("the bag has no steering status for the preroll");
  }
  // The recorded ego at a frame of the preroll: pose, speed and acceleration at t, the steering
  // angle at the end of the coming step (t + frame), as SSv2 looks them up.
  const auto preroll_state = [&](Nanoseconds scenario_t, Nanoseconds frame_period) {
    auto now = bag_ego(scenario_t);
    const auto ahead = bag_ego(scenario_t + frame_period);
    if (!now || !ahead) {
      throw std::runtime_error("the bag has no ego odometry for the preroll");
    }
    now->steering_angle = ahead->steering_angle;
    return *now;
  };
  for (const auto * s : {&frame, &objects, &planner, &controller}) {
    if (s->period <= 0 || s->offset < 0) throw std::runtime_error("periods must be positive and offsets not negative");
  }
  const Nanoseconds base_tick = std::gcd(std::gcd(frame.period, objects.period), std::gcd(planner.period, controller.period));
  std::cout << "periods [ns]: frame " << frame.period << ", objects " << objects.period << ", planner "
            << planner.period << " (offset " << planner.offset << "), control " << controller.period
            << " (offset " << controller.offset << "), base tick (GCD) " << base_tick
            << ", planner->control delay " << options.planner_to_control_delay_ns << "\n"
            << "epoch " << timeline.epoch << " ns, preroll " << static_cast<double>(preroll_ns) * 1e-9
            << " s, max sim " << max_sim_s << " s, objects: " << objects_source
            << std::endl;

  timings.phase("inputs");
  // Where the threads of the process come from (nothing is spun; none should run callbacks).
  std::cout << "threads before SSv2: " << thread_names() << std::endl;

  // The planner's engine and the vector map are made while SSv2 starts: the engine is TensorRT's (no
  // lanelet, no ROS node), the map comes from a process of its own. What uses the map is built after
  // SSv2, in the same order as before (they register lanelet ids in the process-wide counter).
  autoware::ml_planner::MLPlannerCore core(planner_params, vehicle_info);
  core.update_params(planner_params);
  const auto model_path = (fs::path(planner_params.base_model_directory) / planner_params.onnx_model_filename).string();
  auto engine_loaded = std::async(std::launch::async, [&core, &model_path] {
    const auto metadata = autoware::ml_planner::utils::load_model_metadata(
      autoware::ml_planner::utils::model_metadata_path(model_path));
    const auto sha256 = autoware::ml_planner::utils::verify_model_sha256(metadata, model_path);
    core.load_model();
    return sha256;
  });
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  const auto map_config = lockstep_runner::read_map_loader_config(
    options.config + "/map/lanelet2_map_loader.param.yaml", scenario_lanelet2_map(osc.string()));
  auto map_made = std::async(std::launch::async, [&map_config, stamp = to_stamp(timeline.ros_time(0)), &options] {
    const auto begin = std::chrono::steady_clock::now();
    auto bin = lockstep_runner::make_map_bin_cached(map_config, stamp, options.map_cache_dir);
    return std::make_pair(std::move(bin), std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
  });
#endif

  // --- The headless SSv2 ---
  lockstep_runner::declare_ego_parameters({options.vehicle_info, options.simulator_model});
  rclcpp::NodeOptions interpreter_options;
  interpreter_options.append_parameter_override("osc_path", osc.string());
  interpreter_options.append_parameter_override("local_frame_rate", 1e9 / static_cast<double>(frame.period));
  interpreter_options.append_parameter_override("local_real_time_factor", 1.0);
  interpreter_options.append_parameter_override("output_directory", junit_dir.string());
  interpreter_options.append_parameter_override("headless", true);
  interpreter_options.append_parameter_override("consider_pose_by_road_slope", false);
  auto interpreter = std::make_shared<Interpreter>(interpreter_options);
  interpreter->configure();
  if (interpreter->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    throw std::runtime_error("the interpreter did not configure");
  }
  interpreter->activate();
  if (interpreter->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    throw std::runtime_error("the interpreter did not activate");
  }
  // The scenario's clock starts (time 0) in the first step, which then integrates the first frame:
  // after step k SSv2's time is k frames. The runner's clock is 0 before that first step.
  if (!std::isnan(headless::simulationTime())) {
    throw std::runtime_error("the scenario started before the first step");
  }
  const Nanoseconds start_ns = 0;
  lockstep_runner::EgoAdapter ego(EGO_NAME);
  {
    // The vehicle model starts from the recording when there is a preroll; otherwise where the
    // Init actions placed the ego, at the Init's speed.
    auto initial = ego.read();
    if (preroll_ns > 0) {
      initial = preroll_state(start_ns, frame.period);
    } else if (const auto speed = ego.target_speed()) {
      initial.longitudinal_velocity = *speed;
    }
    ego.initialize(initial);
    // Without vehicle_info's wheel_base the ego falls back to the xosc's axle spacing.
    if (std::abs(ego.vehicle_model_wheel_base() - vehicle_info.wheel_base_m) > 1e-9) {
      throw std::runtime_error(
        "the ego's vehicle model has wheel base " + std::to_string(ego.vehicle_model_wheel_base()) +
        ", vehicle_info " + std::to_string(vehicle_info.wheel_base_m));
    }
    std::cout << "ego at start: (" << initial.x << ", " << initial.y << ") yaw " << initial.yaw << " v "
              << initial.longitudinal_velocity << ", vehicle model wheel base " << ego.vehicle_model_wheel_base()
              << std::endl;
  }

  timings.phase("ssv2");
  std::cout << "threads after SSv2: " << thread_names() << std::endl;

  // --- The planner ---
  {
    const auto sha256 = engine_loaded.get();
    timings.phase("planner");
    // The line psim's launch.log has, which the leaderboard reads the model's identity from.
    std::cout << "Loaded model_path=" << model_path << " (sha256=" << sha256 << ")" << std::endl;
  }
  // The vector map as psim's map_loader publishes it (/map/vector_map), made in a child process (the
  // lanelet id counter of this process has been used by SSv2's map). Every Autoware component gets a
  // map of its own from this bin, as each psim node deserializes the topic itself.
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  const auto made_map = map_made.get();
  const auto & map_bin = made_map.first;
  std::cout << "vector map: as map_loader makes it, " << map_bin.data.size() << " bytes, " << made_map.second
            << " s (made while SSv2 started)" << std::endl;
  std::cout << "vector map bin fingerprint " << std::hex << fingerprint(map_bin) << std::dec << std::endl;
  core.set_map(lockstep_runner::map_from_bin(map_bin));
#else
  const auto map_bin = lockstep_runner::make_headless_map_bin();
  std::cout << "vector map: SSv2's map (not map_loader's: built without the replayer)" << std::endl;
  core.set_map(headless::laneletMap());
#endif
  // The node makes a random one; a fixed one keeps the output the same between runs.
  unique_identifier_msgs::msg::UUID generator_uuid{};

  timings.phase("map");
  std::cout << "threads after the planner: " << thread_names() << std::endl;

  // The selector and map_based_prediction take the longest to build (each deserializes the map and
  // builds routing graphs): they are built on threads of their own while the modifier and the control
  // side are built here. Each has its own node and its own map; the map's lanelet ids are registered
  // already (set_map above), so the order they register them in does not matter.
  const auto seconds_since = [](std::chrono::steady_clock::time_point begin) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  };
  auto route = std::make_shared<LaneletRoute>(read_route(options.route, to_stamp(timeline.ros_time(start_ns))));
  {
    const auto initial = ego.read();
    route->start_pose = to_odometry(initial, route->header.stamp).pose.pose;
  }
  auto selector_built = std::async(std::launch::async, [&] {
    const auto begin = std::chrono::steady_clock::now();
    auto stage = std::make_unique<lockstep_runner::TrajectorySelectorStage>(
      lockstep_runner::selector_param_files(options.config, options.vehicle_info), map_bin, *route,
      timeline.ros_time(start_ns));
    return std::make_pair(std::move(stage), seconds_since(begin));
  });
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  struct PredictionStage
  {
    rclcpp::Node::SharedPtr node;  // outlives the prediction (members are destroyed in reverse order)
    std::unique_ptr<lockstep_runner::Prediction> prediction;
    double seconds = 0.0;
  };
  auto prediction_built = std::async(std::launch::async, [&] {
    const auto begin = std::chrono::steady_clock::now();
    PredictionStage stage;
    // Its own node (it declares the node's parameters) and its own map from the bin.
    stage.node = lockstep_runner::make_node(
      "map_based_prediction", {options.config + "/perception/object_recognition/prediction/map_based_prediction.param.yaml"},
      timeline.ros_time(start_ns));
    stage.prediction = std::make_unique<lockstep_runner::Prediction>(*stage.node, map_bin);
    stage.seconds = seconds_since(begin);
    return stage;
  });
#endif

  // --- The trajectory modifier ---
  lockstep_runner::TrajectoryModifierStage modifier(
    lockstep_runner::modifier_param_files(options.config, options.simulator_model), map_bin,
    timeline.ros_time(start_ns),
    options.test_disable_mppi ? std::vector<std::string>{"-p", "mppi_optimizer.enabled:=false"} : std::vector<std::string>{});
  if (options.test_disable_mppi) {
    std::cout << "TEST: MPPI disabled (mppi_optimizer.enabled "
              << modifier.node()->get_parameter("mppi_optimizer.enabled").as_bool() << ")" << std::endl;
  }
  {
    std::cout << "trajectory modifier: plugins";
    for (const auto & name : modifier.plugin_names()) std::cout << ' ' << name;
    std::cout << std::endl;
  }
  // --- The safety planner (the backup generator), when asked for ---
#ifdef LR_SAFETY_PLANNER
  std::unique_ptr<lockstep_runner::SafetyPlannerStage> safety_planner;
  if (options.safety_planner) {
    // Its ~/input/external_velocity_limit_mps is /planning/scenario_planning/max_velocity_default, which psim
    // publishes as inf (planning.hpp): the constraint then bounds nothing.
    safety_planner = std::make_unique<lockstep_runner::SafetyPlannerStage>(
      lockstep_runner::safety_planner_param_files(options.config, options.vehicle_info), map_bin,
      timeline.ros_time(start_ns), std::numeric_limits<double>::infinity());
    std::cout << "safety planner: every " << safety_planner->period_ns() << " ns (offset "
              << options.safety_planner_offset_ns << "), constraints";
    for (const auto & name : safety_planner->constraint_generator_names()) std::cout << ' ' << name;
    std::cout << ", planner " << safety_planner->trajectory_planner_name() << std::endl;
  } else {
    std::cout << "safety planner: off" << std::endl;
  }
  const Schedule safety_planner_schedule{
    safety_planner ? safety_planner->period_ns() : 100'000'000, options.safety_planner_offset_ns};
  const auto next_safety_planner = [&](Nanoseconds after) {
    return safety_planner ? next_due(safety_planner_schedule, after) : std::numeric_limits<Nanoseconds>::max();
  };
#else
  const auto next_safety_planner = [](Nanoseconds) { return std::numeric_limits<Nanoseconds>::max(); };
#endif
  // e-Palette's launcher caps the speed through external_velocity_limit_selector (max_vel, once at start,
  // transient_local); the modifier's ExternalVelocityLimit plugin applies it.
  rclcpp::Publisher<autoware_internal_planning_msgs::msg::VelocityLimit>::SharedPtr external_velocity_limit;
  if (const auto max_vel = lockstep_runner::launcher_external_velocity_limit(options.config)) {
    external_velocity_limit = modifier.node()->create_publisher<autoware_internal_planning_msgs::msg::VelocityLimit>(
      "~/input/external_velocity_limit_mps", rclcpp::QoS{1}.transient_local());
    autoware_internal_planning_msgs::msg::VelocityLimit limit;
    limit.stamp = to_stamp(timeline.ros_time(start_ns));
    limit.max_velocity = static_cast<float>(*max_vel);
    external_velocity_limit->publish(limit);
    std::cout << "external velocity limit: " << limit.max_velocity << " m/s (external_velocity_limit_selector)"
              << std::endl;
  }
  timings.phase("modifier");
  std::cout << "threads after the modifier: " << thread_names() << std::endl;
  // Built 1 s before t=0: the PID's m_last_running_time starts at the construction time, and a node
  // built right before its first run lets the PID start off for the first 0.1 s (psim builds it long
  // before the scenario).
  TrajectoryFollower follower(control_param_files, timeline.ros_time(start_ns) - CONTROLLER_LEAD_NS);
  // The controller must not see the ego's simulator model parameters (vel_lim is one of them).
  std::cout << "controller: trajectory_reference_mode " << follower.reference_mode()
            << ", simulator_model parameters reached it: " << (follower.has_override("vel_lim") ? "YES" : "no")
            << std::endl;
  {
    auto & parameters = common::getParameterNode();
    const auto version =
      parameters.get_parameter("delay_steer_acc_geared_for_diffusion_planner.version").as_int();
    // Whether the steer / accel equations also read the state at t-d (the model's default) or only
    // the commands are delayed (wo_fall_guard's values, which the full-RHS delay can make diverge).
    const auto state_feedback_delay_name = "delay_steer_acc_geared_for_diffusion_planner.v" +
                                           std::to_string(version) + ".state_feedback_delay";
    const bool state_feedback_delay = not parameters.has_parameter(state_feedback_delay_name) or
                                      parameters.get_parameter(state_feedback_delay_name).as_bool();
    std::cout << "ego parameters (" << parameters.get_fully_qualified_name() << "): vehicle_model_type "
              << parameters.get_parameter("vehicle_model_type").as_string() << ", wheel_base "
              << parameters.get_parameter("wheel_base").as_double() << ", diffusion planner model v"
              << version << ", state feedback delay " << (state_feedback_delay ? "yes" : "no (input only)")
              << std::endl;
  }

  timings.phase("controller");
  std::cout << "threads after the controller: " << thread_names() << std::endl;

  // --- The control side after the controller, and the system side (MRM) ---
  lockstep_runner::VehicleCmdGate gate(lockstep_runner::read_gate_params(
    control_dir + "/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml", options.vehicle_info));
  {
    // The gate's previous command starts from the ego's state, as the gate does before Autoware
    // controls (otherwise its first filter would rate-limit from zero).
    const auto initial = ego.read();
    gate.seed(timeline.ros_time(start_ns), initial.longitudinal_velocity, initial.longitudinal_acceleration,
              initial.steering_angle);
  }
  lockstep_runner::PredictedTrajectoryTap mpc_predicted_tap(follower.node());
  if (!mpc_predicted_tap.intra_process()) {
    throw std::runtime_error("the controller's node is not intra-process: the MPC prediction would go through DDS");
  }
  lockstep_runner::ControlValidation validation(
    {control_dir + "/control_validator/control_validator.param.yaml", options.vehicle_info}, timeline.ros_time(start_ns));
  validation.set_lanelet_map(autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(map_bin)));
  lockstep_runner::MrmChain mrm(lockstep_runner::psim_mrm_config(options.config));
  // MPPI (a modifier plugin) polls the MPC's predicted trajectory on the modifier node's
  // ~/input/mpc_predicted_trajectory. psim delivers it over DDS; here it is published on the same node
  // and a probe on that topic checks that the message has been delivered when publish() returns.
  const auto mpc_predicted_publisher = modifier.node()->create_publisher<Trajectory>("~/input/mpc_predicted_trajectory", rclcpp::QoS{1});
  const auto probe_node = lockstep_runner::make_node("mpc_predicted_probe", {}, timeline.ros_time(start_ns));
  const auto mpc_predicted_probe = probe_node->create_subscription<Trajectory>(
    mpc_predicted_publisher->get_topic_name(), rclcpp::QoS{1}, [](Trajectory::ConstSharedPtr) {});
  // Debug only (not written to the mcap, does not feed anything): MPPI reports its nominal seed source
  // in the modifier's /diagnostics ("trajectory_modifier: mppi_cost_breakdown"), read back here to
  // count how often the MPC prediction was used, as psim's bag shows it.
  const auto modifier_diagnostics_probe = probe_node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS{100}, [](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr) {});
  std::map<std::string, size_t> mppi_seed_counts;
  timings.phase("gate+validator+mrm");
  std::cout << "threads after the control side: " << thread_names() << std::endl;
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  // --- map_based_prediction (built on its thread above) ---
  const auto prediction_stage = prediction_built.get();
  auto & prediction = *prediction_stage.prediction;
  std::cout << "map_based_prediction: built in " << prediction_stage.seconds << " s (beside the modifier and the control side)"
            << std::endl;
  const char * prediction_source = "map_based_prediction";
#else
  const char * prediction_source = "none (empty PredictedObjects)";
#endif
  timings.phase("prediction");
  std::cout << "predicted objects: " << prediction_source << "\nthreads after the prediction: " << thread_names() << std::endl;
  Output output(out / "scenario", options.trace, timeline, options.mcap_profile == "eval", !options.no_trace);
  output.write(*route, TOPIC_ROUTE, start_ns);
  timings.phase("output");

  // --- The trajectory selector (needs the route, which it gets once, transient local; built on its thread above) ---
  const auto selector_stage = selector_built.get();
  auto & selector = *selector_stage.first;
  std::cout << "trajectory selector: built in " << selector_stage.second << " s (beside the modifier and the control side), fallback period "
            << selector.fallback_period_ns() << " ns" << std::endl;
  timings.phase("selector");
  std::cout << "threads after the selector: " << thread_names() << std::endl;

  // --- State carried between ticks ---
  // map_based_prediction runs on a thread of its own while the loop goes on: what it is given is
  // fixed when it starts, and its result is needed only by the modifier and the selector (the
  // planner does not read predicted objects). settle_prediction() waits for it before they run and
  // before the next prediction (it is stateful, one call at a time). The output keeps its order
  // (Output::hold).
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  std::future<std::pair<autoware_perception_msgs::msg::PredictedObjects, double>> predicting;
  Nanoseconds predicting_since = 0;
#endif
  std::vector<std::shared_ptr<const Odometry>> pending_odometry;
  std::vector<std::shared_ptr<const TrackedObjects>> pending_objects;
  std::vector<std::shared_ptr<const TrafficLightGroupArray>> pending_signals;
  std::vector<std::shared_ptr<const TurnIndicatorsReport>> pending_turn;
  std::vector<std::shared_ptr<const SteeringReport>> pending_steering;
  std::optional<builtin_interfaces::msg::Time> last_objects_stamp;
  // Test only (--test-planner-signals): psim's recorded signals for the planner, by scenario time.
  const auto planner_signals =
    options.test_planner_signals.empty()
      ? std::vector<std::pair<Nanoseconds, TrafficLightGroupArray>>{}
      : read_planner_signals(options.test_planner_signals, [&](Nanoseconds at) { return to_stamp(timeline.ros_time(at)); });
  size_t next_planner_signal = 0;
  if (!planner_signals.empty()) {
    std::cout << "TEST: the planner gets " << planner_signals.size() << " recorded psim signal messages from "
              << options.test_planner_signals << std::endl;
  }
  std::deque<std::pair<Nanoseconds, Trajectory>> in_flight;  // planned, not yet at the controller
  std::optional<Trajectory> reference;
  std::optional<rclcpp::Time> reference_received_at;
  ControlCommand command;
  std::uint8_t turn_report = TurnIndicatorsReport::DISABLE;
  EgoState state;
  std::vector<double> inference_ms, planner_ms, control_ms;
  size_t frames = 0, plans = 0, trajectories = 0, controls = 0, skipped_cycles = 0;
  // The planning side after the planner: what the modifier and the selector poll, latest of each.
  lockstep_runner::PlanningInputs planning_inputs;
  planning_inputs.route = route;
  // One traffic signals message to the outputs, the planner and the prediction / modifier / selector.
  const auto hand_signals = [&](TrafficLightGroupArray message, Nanoseconds tick) {
    output.write(message, TOPIC_TRAFFIC_SIGNALS, tick);
    output.trace("S", tick, {static_cast<double>(message.traffic_light_groups.size())});
    auto shared = std::make_shared<const TrafficLightGroupArray>(std::move(message));
    if (planner_signals.empty()) pending_signals.push_back(shared);
    // The modifier and the selector poll the latest message only.
    planning_inputs.traffic_signals = shared;
  };
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
  const auto settle_prediction = [&] {
    if (!predicting.valid()) return;
    auto [predicted, work_ms] = timings.timed("prediction wait", [&] { return predicting.get(); });
    auto & work = timings.parts["prediction"];
    work.first += work_ms;
    ++work.second;
    const auto shared = std::make_shared<const autoware_perception_msgs::msg::PredictedObjects>(std::move(predicted));
    output.release([&] {
      if (output.trace_enabled()) output.trace_hash("R", predicting_since, {fingerprint(*shared)});
      output.write(*shared, TOPIC_PREDICTED_OBJECTS, predicting_since);
    });
    planning_inputs.predicted_objects = shared;
  };
#else
  const auto settle_prediction = [] {};
#endif
  // The selector's fallback timer: due fallback_period after the last generative message, then every
  // period until the next one (rclcpp's timer reset in on_anchor_trajectories).
  std::optional<Nanoseconds> fallback_due;
  size_t modifier_runs = 0, mppi_cycles = 0, selector_cycles = 0, selector_outputs = 0, fallbacks = 0,
         selector_error_cycles = 0;
  std::map<std::string, size_t> modified_counts, error_counts;
  // The generator of each selected trajectory (the adapter's best_generator_name; "-" where it does not tell).
  std::map<std::string, size_t> selected_counts;
  // One line per selector cycle (the trace's L line, with the selected generator and its score), for the
  // analysis of which generator drove the ego. Not part of psim's outputs.
  std::ofstream selector_log(out / "selector_cycles.csv");
  selector_log << "scenario_t_ns,trigger,candidates,valid,best_generator,best_score,skipped,errors,rejected\n";
#ifdef LR_SAFETY_PLANNER
  size_t safety_planner_cycles = 0, safety_planner_published = 0, safety_planner_normal = 0,
         safety_planner_cautious = 0, safety_planner_backup_selections = 0;
  std::string safety_planner_last_skipped, safety_planner_died;
  // The selector node's fallback timer starts with the node (update_fallback_timer in its constructor),
  // not with the first generative message; with no backup generator, a fallback before it would find
  // nothing to select, which is why the runner has started the timer at the first generative message.
  // With the safety planner its candidates are there before the ML planner's.
  if (safety_planner) {
    fallback_due = start_ns + selector.fallback_period_ns();
  }
#endif
  // The control and system side.
  const Schedule system{SYSTEM_PERIOD_NS, 0};
  // The emergency stop operator's timer (30 Hz): during an emergency the gate also filters on its ticks.
  const Schedule emergency_operator{EMERGENCY_OPERATOR_PERIOD_NS, 0};
  // default_adapi's MotionNode: pauses the gate after the ego stops for 1 s, resumes on a start request.
  lockstep_runner::MotionPause motion;
  bool last_paused = false;
  size_t paused_gate_outputs = 0;
  std::optional<Trajectory> last_planning_trajectory;  // /planning/trajectory, as control_validator polls it
  std::optional<Trajectory> mpc_predicted;              // the latest MPC predicted trajectory
  std::optional<Control> controller_command;            // the latest /control/trajectory_follower/control_cmd
  Control emergency_command;                            // the latest /system/emergency/control_cmd
  size_t gate_outputs = 0, validations = 0, mrm_ticks = 0, mrm_operating_ticks = 0, mrm_entries = 0;
  std::map<std::string, size_t> control_error_counts;
  std::uint16_t last_mrm_state = MrmState::NORMAL;
  // One selector cycle: its diagnostics, and its trajectory to the controller.
  const auto handle_verdict = [&](const lockstep_runner::SelectorVerdict & verdict, Nanoseconds tick) {
    ++selector_cycles;
    const auto tick_stamp = to_stamp(timeline.ros_time(tick));
    std::string errors;
    if (verdict.validated) {
      const auto diagnostics = verdict.diagnostics(tick_stamp);
      output.write(diagnostics, TOPIC_DIAGNOSTICS, tick);
      mrm.report(timeline.ros_time(tick), diagnostics);
      const auto names = verdict.errors();
      for (const auto & name : names) {
        ++error_counts[name];
        errors += (errors.empty() ? "" : ",") + name;
      }
      if (!names.empty()) ++selector_error_cycles;
    }
    if (verdict.trajectory) {
      ++selector_outputs;
      output.write(*verdict.trajectory, TOPIC_TRAJECTORY, tick);
      last_planning_trajectory = *verdict.trajectory;
      if (verdict.turn_indicators) {
        output.write(*verdict.turn_indicators, TOPIC_TURN_INDICATORS_COMMAND, tick);
        if (verdict.turn_indicators->command != TurnIndicatorsCommand::NO_COMMAND) {
          turn_report = verdict.turn_indicators->command;
          ego.set_turn_indicator(turn_report);
        }
      }
      in_flight.emplace_back(tick + options.planner_to_control_delay_ns, *verdict.trajectory);
      ++selected_counts[verdict.best_generator.empty() ? "-" : verdict.best_generator];
    }
    selector_log << tick << ','
                 << (verdict.trigger == lockstep_runner::SelectorVerdict::Trigger::MAIN ? "main" : "backup") << ','
                 << verdict.candidates << ',' << verdict.valid << ','
                 << (verdict.trajectory ? (verdict.best_generator.empty() ? "-" : verdict.best_generator) : "") << ','
                 << (verdict.trajectory ? std::to_string(verdict.best_score) : "") << ','
                 << (verdict.skipped.empty() ? "" : "skipped") << ','
                 << [&] {
                      std::string listed = errors;  // the names, ';' between them (',' separates the columns)
                      std::replace(listed.begin(), listed.end(), ',', ';');
                      return listed;
                    }()
                 << ',' << [&] {
                      std::string listed;  // "<generator>:<status>|<status>", ';' between candidates
                      for (const auto & entry : verdict.rejected) listed += (listed.empty() ? "" : ";") + entry;
                      return listed;
                    }()
                 << '\n';
    if (output.trace_enabled()) {
      std::ostringstream line;
      line << (verdict.trigger == lockstep_runner::SelectorVerdict::Trigger::MAIN ? "main" : "backup") << ' '
           << verdict.candidates << ' ' << verdict.valid << ' ' << std::hex
           << (verdict.trajectory ? fingerprint(*verdict.trajectory) : 0) << std::dec << ' '
           << (verdict.skipped.empty() ? "-" : "skipped") << ' ' << (errors.empty() ? "-" : errors);
      output.trace_text("L", tick, line.str());
    }
    if (!verdict.skipped.empty() || !errors.empty()) {
      std::cout << "  t=" << static_cast<double>(tick) * 1e-9 << " s: selector ("
                << (verdict.trigger == lockstep_runner::SelectorVerdict::Trigger::MAIN ? "main" : "backup")
                << ") " << (verdict.skipped.empty() ? "" : "skipped: " + verdict.skipped + " ")
                << (errors.empty() ? "" : "ERROR " + errors) << std::endl;
    }
  };
  Nanoseconds max_drift_ns = 0;  // |SSv2's time - the runner's clock| over the steps

  int exit_code = PASS;
  std::string end = "running";
  Nanoseconds t = start_ns;
  for (;; t = std::min({next_due(frame, t), next_due(objects, t), next_due(planner, t), next_due(controller, t),
                         next_due(system, t), next_due(emergency_operator, t), next_safety_planner(t),
                         fallback_due.value_or(std::numeric_limits<Nanoseconds>::max())})) {
    const auto stamp = to_stamp(timeline.ros_time(t));
    const double scenario_s = static_cast<double>(t) * 1e-9;

    // 1. SSv2 frame
    if (frame.due(t)) {
      if (t > start_ns) {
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
      }
      if (t > start_ns && t < preroll_ns) {
        ego.initialize(preroll_state(t, frame.period));
      }
      state = ego.read();
      motion.observe(timeline.ros_time(t), std::abs(state.longitudinal_velocity));
      const auto odometry = std::make_shared<const Odometry>(to_odometry(state, stamp));
      auto steering = std::make_shared<SteeringReport>();
      steering->stamp = stamp;
      steering->steering_tire_angle = static_cast<float>(state.steering_angle);
      auto turn = std::make_shared<TurnIndicatorsReport>();
      turn->stamp = stamp;
      turn->report = turn_report;
      auto acceleration = std::make_shared<AccelWithCovarianceStamped>();
      acceleration->header.stamp = stamp;
      acceleration->header.frame_id = "base_link";
      acceleration->accel.accel.linear.x = state.longitudinal_acceleration;
      if (t == start_ns) {
        // psim's one /initialpose3d: the start pose, with the covariance psim records.
        geometry_msgs::msg::PoseWithCovarianceStamped initial;
        initial.header = odometry->header;
        initial.pose.pose = odometry->pose.pose;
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
      output.write(velocity, TOPIC_VELOCITY_STATUS, t);
      pending_odometry.push_back(odometry);
      planning_inputs.odometry = odometry;
      planning_inputs.acceleration = acceleration;
      planning_inputs.steering = steering;
      // Traffic signals, once per frame (as SSS's reproducer publishes them): all the recorded ones
      // up to t, oldest first, or the test ones instead.
      std::vector<TrafficLightGroupArray> signals;
      if (!options.test_signals.empty()) {
        signals.push_back(test_signals(options.test_signals, stamp));
        if (frames == 0) {
          std::cout << "test signals: " << signals.back().traffic_light_groups.size() << " groups, all "
                    << options.test_signals << std::endl;
        }
      } else if (!reproducer) {
        signals = bag_signals(t);
      }
      for (auto & message : signals) hand_signals(std::move(message), t);
      pending_steering.push_back(steering);
      pending_turn.push_back(turn);
      output.write(*odometry, TOPIC_ODOMETRY, t);
      output.write(*acceleration, TOPIC_ACCELERATION, t);
      output.write(*steering, TOPIC_STEERING, t);
      output.write(*turn, TOPIC_TURN_INDICATORS, t);
      output.write(entity_status(scenario_s), TOPIC_ENTITY_STATUS, t);
      output.trace(
        "F", t, {state.x, state.y, state.z, state.yaw, state.longitudinal_velocity, state.lateral_velocity,
                 state.yaw_rate, state.longitudinal_acceleration, state.steering_angle});
    }

    // 2. recorded objects. Without a recording (or before its first message) the planner still
    // gets empty objects with an advancing stamp: it plans nothing until it has received some.
    if (objects.due(t)) {
      auto message = recorded->at(t, state);
      if (!message) {
        message.emplace();
        message->header.stamp = stamp;
        message->header.frame_id = "map";
      }
      // A new message is told by the bag's stamp; it reaches the planner stamped with this tick,
      // as psim's reproducer stamps what it publishes.
      // The reproducer publishes every frame, the same message again too (restamped).
      if (reproducer || !last_objects_stamp || message->header.stamp != *last_objects_stamp) {
        last_objects_stamp = message->header.stamp;
        message->header.stamp = stamp;
        auto shared = std::make_shared<const TrackedObjects>(std::move(*message));
        pending_objects.push_back(shared);
        output.write(*shared, TOPIC_TRACKED_OBJECTS, t);
        output.trace("O", t, {static_cast<double>(rclcpp::Time(shared->header.stamp).nanoseconds()),
                              static_cast<double>(shared->objects.size())});
        planning_inputs.tracked_objects = shared;
        // map_based_prediction runs on each tracked objects message, with the latest signals.
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
        settle_prediction();
        output.hold();
        predicting_since = t;
        predicting = std::async(
          std::launch::async,
          [&prediction, objects = shared, signals = planning_inputs.traffic_signals, ros_time = timeline.ros_time(t)] {
            const auto begin = std::chrono::steady_clock::now();
            auto predicted = prediction.predict(*objects, signals.get(), ros_time);
            return std::make_pair(
              std::move(predicted), std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
          });
#else
        auto predicted = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
        predicted->header = shared->header;
        output.trace_hash("R", t, {fingerprint(*predicted)});
        output.write(*predicted, TOPIC_PREDICTED_OBJECTS, t);
        planning_inputs.predicted_objects = predicted;
#endif
      }
#ifdef LOCKSTEP_RUNNER_WITH_REPLAYER
      // The reproducer's signals for this frame, after its objects (the sensor publishes them after the
      // objects; prediction above used the previous frame's), unless test signals replace them.
      if (reproducer && options.test_signals.empty()) {
        if (auto signals = reproducer->traffic_signals()) hand_signals(std::move(*signals), t);
      }
#endif
    }

    // Test only: psim's recorded signals reach the planner at their log time.
    while (next_planner_signal < planner_signals.size() && planner_signals[next_planner_signal].first <= t) {
      pending_signals.push_back(
        std::make_shared<const TrafficLightGroupArray>(planner_signals[next_planner_signal++].second));
    }
#ifdef LR_SAFETY_PLANNER
    // 3a. the safety planner (SafetyPlannerNode::on_timer), its candidates to the selector's backup input.
    // Before the ML planner in a tick that is due for both, so that a selection in this tick sees them.
    if (safety_planner && safety_planner_schedule.due(t)) {
      ++safety_planner_cycles;
      settle_prediction();  // it reads the predicted objects
      const auto planned = timings.timed("safety planner", [&] {
        return safety_planner->process(planning_inputs, timeline.ros_time(t));
      });
      if (planned.skipped != safety_planner_last_skipped) {
        // Logged when the reason changes (the node throttles its warnings to 5 s).
        std::cout << "  t=" << scenario_s << " s: safety planner "
                  << (planned.skipped.empty() ? std::string("planning again") : planned.skipped)
                  << (planned.published ? "" : " (nothing published)") << std::endl;
        safety_planner_last_skipped = planned.skipped;
      }
      if (planned.skipped.rfind("died: ", 0) == 0) safety_planner_died = planned.skipped.substr(6);
      if (output.trace_enabled()) {
        std::ostringstream line;
        line << (planned.published ? 1 : 0) << ' ' << (planned.normal ? 1 : 0) << ' ' << (planned.cautious ? 1 : 0)
             << ' ' << std::hex << (planned.published ? fingerprint(planned.output) : 0);
        output.trace_text("B", t, line.str());
      }
      if (planned.published) {
        ++safety_planner_published;
        safety_planner_normal += planned.normal ? 1 : 0;
        safety_planner_cautious += planned.cautious ? 1 : 0;
        output.write(planned.output, TOPIC_BACKUP_CANDIDATES, t);
        // on_trajectories: selects at once only in the BACKUP trigger mode, and resets the fallback timer then.
        if (const auto verdict = selector.on_backup(planned.output, planning_inputs, timeline.ros_time(t))) {
          ++safety_planner_backup_selections;
          handle_verdict(*verdict, t);
          fallback_due = t + selector.fallback_period_ns();
        }
      }
    }
#endif

    // 3. planner (MLPlanner::on_timer, without its debug outputs)
    if (planner.due(t)) {
      const auto begin = std::chrono::steady_clock::now();
      if (!options.test_planner_queue_all) {
        // The node's subscriptions are InterProcessPollingSubscriber<All> with QoS{1} (keep last 1):
        // a take returns only the newest message since the previous cycle; the traffic signals' QoS{10}
        // keeps the newest 10.
        const auto keep_newest = [](auto & queue, size_t depth) {
          if (queue.size() > depth) queue.erase(queue.begin(), queue.end() - static_cast<std::ptrdiff_t>(depth));
        };
        keep_newest(pending_odometry, 1);
        keep_newest(pending_objects, 1);
        keep_newest(pending_turn, 1);
        keep_newest(pending_steering, 1);
        keep_newest(pending_signals, 10);
      }
      auto tracked = pending_objects;
      if (remap_unsupported_objects) {
        tracked = autoware::ml_planner::utils::remap_unsupported_objects_to_pedestrian(tracked);
      }
      const auto buffer = timings.timed("planner update_buffer", [&] {
        return core.update_buffer(pending_odometry, tracked, pending_signals, pending_turn, pending_steering, route);
      });
      pending_odometry.clear();
      pending_objects.clear();
      pending_signals.clear();
      pending_turn.clear();
      pending_steering.clear();
      std::string skipped;
      if (!buffer) {
        skipped = "buffer: " + buffer.error();
      } else if (auto input = timings.timed("planner input", [&] { return core.create_input_data(buffer.value()); }); !input) {
        skipped = "input: " + input.error();
      } else {
        auto input_map = std::move(input.value());
        const rclcpp::Time frame_time = core.frame_time();
        if (plans == 0) {
          // What the node reports in its inference diagnostics, for the first cycle.
          std::cout << "  first planner input at t=" << scenario_s << " s:";
          // (the route is "route_lanes" in an earlier planner: only the keys this one has)
          for (const auto * key : {"lanes", "route_waypoints", "route_lanes", "intersection_area", "stop_lines", "road_borders",
                                   "neighbor_agents_past"}) {
            if (input_map.count(key) == 0) continue;
            std::cout << ' ' << key << ' ' << core.count_valid_elements(input_map, key);
          }
          const auto light = core.get_first_traffic_light_on_route();
          std::cout << ", first traffic light on the route: group " << light.traffic_light_group_id << " with "
                    << light.elements.size() << " elements" << std::endl;
        }
        timings.timed("planner normalize", [&] { autoware::ml_planner::preprocess::normalize_input_data(input_map); });
        if (!timings.timed("planner check", [&] { return autoware::ml_planner::utils::check_input_map(input_map); })) {
          skipped = "input contains invalid values";
        } else if (const auto inference = timings.timed("planner inference", [&] { return core.run_inference(input_map); }); !inference) {
          skipped = "inference: " + inference.error();
        } else {
          inference_ms.push_back(inference->inference_time_ms);
          const auto result = timings.timed("planner output", [&] {
#ifdef LR_ML_PLANNER_ACCEL
            // The node's postprocessing takes the measured acceleration (the last /localization/acceleration it
            // received, 0 before there is one), the jerk model's initial state.
            return core.create_planner_output(
              *inference, frame_time, generator_uuid, core.current_steering_angle(),
              planning_inputs.acceleration ? planning_inputs.acceleration->accel.accel.linear.x : 0.0);
#else
            return core.create_planner_output(*inference, frame_time, generator_uuid, core.current_steering_angle());
#endif
          });
          ++plans;
#ifdef LR_SELECTOR_SEPARATE_RANKER
          // There the planner publishes /planning/turn_indicators_cmd itself, every cycle that gets this far
          // (diffusion_planner.launch.xml remaps its output there; the adapter's goes to its own topic).
          output.write(result.turn_indicators_command, TOPIC_TURN_INDICATORS_COMMAND, t);
          if (result.turn_indicators_command.command != TurnIndicatorsCommand::NO_COMMAND) {
            turn_report = result.turn_indicators_command.command;
            ego.set_turn_indicator(turn_report);
          }
#endif
          if (result.raw_trajectory) {
            output.write(*result.raw_trajectory, TOPIC_RAW_TRAJECTORY, t);
          }
          if (result.trajectory) {
            ++trajectories;
            output.write(*result.trajectory, TOPIC_PLANNER_TRAJECTORY, t);
          }
          if (output.trace_enabled()) {
            output.trace_hash(
              "P", t,
              {static_cast<std::uint64_t>(result.optimization_debug.solver_status),
               result.raw_trajectory ? fingerprint(*result.raw_trajectory) : 0,
               result.trajectory ? fingerprint(*result.trajectory) : 0});
          }
          // The node publishes the candidates only when some optimization succeeded; they drive the
          // modifier, whose output drives the selector (/planning/trajectory).
          if (!result.candidate_trajectories.candidate_trajectories.empty()) {
            output.write(result.candidate_trajectories, TOPIC_PLANNER_CANDIDATES, t);
            settle_prediction();
            const auto modified = timings.timed("modifier", [&] {
              return modifier.process(result.candidate_trajectories, planning_inputs, timeline.ros_time(t));
            });
            ++modifier_runs;
            std::string names;
            bool mppi = false;
            for (const auto & name : modified.modified) {
              ++modified_counts[name];
              mppi = mppi || name == "TrajectoryMppiOptimizer";
              names += (names.empty() ? "" : ",") + name;
            }
            mppi_cycles += mppi ? 1 : 0;
            {
              diagnostic_msgs::msg::DiagnosticArray array;
              rclcpp::MessageInfo info;
              while (modifier_diagnostics_probe->take(array, info)) {
                for (const auto & status : array.status) {
                  if (status.name != "trajectory_modifier: mppi_cost_breakdown") continue;
                  std::string source = "-", mpc = "-";
                  for (const auto & value : status.values) {
                    if (value.key == "nominal/seed_source") source = value.value;
                    if (value.key == "nominal/mpc_predicted_trajectory_status") mpc = value.value;
                  }
                  ++mppi_seed_counts[source + "/" + mpc];
                }
              }
            }
            if (output.trace_enabled()) {
              output.trace_text(
                "M", t,
                (modified.published ? "" : "skipped ") + (names.empty() ? std::string("-") : names) + " " +
                  [&] {
                    std::ostringstream hash;
                    hash << std::hex << (modified.published ? fingerprint(modified.output) : 0);
                    return hash.str();
                  }());
            }
            if (modified.parameter_updates > 0) {
              std::cout << "  t=" << scenario_s << " s: modifier update_params (parameters changed since the last cycle)" << std::endl;
            }
            if (!modified.published) {
              std::cout << "  t=" << scenario_s << " s: modifier skipped (" << modified.skipped << ")" << std::endl;
            } else {
              output.write(modified.output, TOPIC_MODIFIED_CANDIDATES, t);
              handle_verdict(timings.timed("selector", [&] {
                return selector.on_generative(modified.output, planning_inputs, timeline.ros_time(t));
              }), t);
              fallback_due = t + selector.fallback_period_ns();
            }
          }
        }
      }
      if (!skipped.empty()) {
        output.trace_hash("P", t, {});
        if (++skipped_cycles % 10 == 1) {
          std::cout << "  t=" << scenario_s << " s: planner skipped (" << skipped << "), "
                    << skipped_cycles << " cycles skipped so far" << std::endl;
        }
      }
      planner_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
    }

    // 3b. the selector's fallback timer: no generative message for a period
    if (fallback_due && t == *fallback_due) {
      ++fallbacks;
      settle_prediction();
      handle_verdict(selector.on_fallback(planning_inputs, timeline.ros_time(t)), t);
      *fallback_due += selector.fallback_period_ns();
    }

    // 4. controller, on the latest trajectory that has reached it
    while (!in_flight.empty() && in_flight.front().first <= t) {
      reference = std::move(in_flight.front().second);
      reference_received_at = rclcpp::Time(timeline.ros_time(t), RCL_ROS_TIME);
      in_flight.pop_front();
    }
    if (controller.due(t) && reference) {
      const auto begin = std::chrono::steady_clock::now();
      control::trajectory_follower::InputData input;
      input.current_trajectory = *reference;
#ifdef LR_CTRL_TRAJECTORY_RECEIVED_AT
      input.trajectory_received_at = reference_received_at;
#endif
      input.current_odometry = to_odometry(state, stamp);
      input.current_steering.stamp = stamp;
      input.current_steering.steering_tire_angle = static_cast<float>(state.steering_angle);
      input.current_accel.header.stamp = stamp;
      input.current_accel.header.frame_id = "base_link";
      input.current_accel.accel.accel.linear.x = state.longitudinal_acceleration;
      input.current_operation_mode.mode = OperationModeState::AUTONOMOUS;
      input.current_operation_mode.is_autoware_control_enabled = true;
      if (const auto result = timings.timed("mpc+pid", [&] { return follower.run(timeline.ros_time(t), input); })) {
        ++controls;
        controller_command = *result;
        output.write(*result, TOPIC_CONTROLLER_COMMAND, t);
        // The MPC's predicted trajectory of this run: to control_validator, and to MPPI.
        if (auto predicted = mpc_predicted_tap.take(timeline.ros_time(t))) {
          mpc_predicted = std::move(*predicted);
          output.write(*mpc_predicted, TOPIC_MPC_PREDICTED, t);
          mpc_predicted_publisher->publish(*mpc_predicted);
          Trajectory probed;
          rclcpp::MessageInfo info;
          if (!mpc_predicted_probe->take(probed, info) || probed.header.stamp != mpc_predicted->header.stamp) {
            throw std::runtime_error("the MPC predicted trajectory was not delivered when publish() returned");
          }
        }
      }
      control_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
    }
    // 5. vehicle_cmd_gate on each command it receives: the controller's (above), and during an
    // emergency also the emergency stop operator's (its own 30 Hz timer). Its output goes
    // to the ego (for the next step), to the operator and to control_validator.
    const bool controller_ran = controller.due(t) && reference && controller_command &&
                                rclcpp::Time(controller_command->stamp).nanoseconds() == timeline.ros_time(t);
    if (system.due(t)) motion.on_timer(timeline.ros_time(t));
    if (emergency_operator.due(t)) {
      emergency_command = mrm.update_operator(timeline.ros_time(t));
      if (mrm.emergency_stop_operating()) {
        output.write(emergency_command, TOPIC_EMERGENCY_CONTROL, t);
      }
    }
    const bool emergency_input = emergency_operator.due(t) && mrm.is_system_emergency() && controller_command;
    if (controller_ran || emergency_input) {
      lockstep_runner::GateInputs in;
      // The command that arrived: the controller's, or on an operator tick the operator's (psim's
      // onEmergencyCtrlCmd publishes emergency_commands_, whose stamp the output keeps).
      in.command = controller_ran ? *controller_command : emergency_command;
      in.velocity = state.longitudinal_velocity;
      in.acceleration = state.longitudinal_acceleration;
      in.steering = state.steering_angle;
      in.system_emergency = mrm.is_system_emergency();
      in.emergency_command = emergency_command;
      in.paused = motion.paused();
      // Test only: hold the pause to a given time (e.g. psim's recorded resume) once it has begun.
      if (options.test_hold_pause_until_s && paused_gate_outputs > 0 && scenario_s < *options.test_hold_pause_until_s) {
        in.paused = true;
      }
      // The gate's clock is the loop's (monotonic, one call per tick), not the input's stamp: psim's two
      // inputs' stamps can go back and forth, which would make the filter's dt negative.
      const auto gated = timings.timed("gate", [&] { return gate.filter(timeline.ros_time(t), in); });
      motion.on_start_requested(timeline.ros_time(t), gate.is_start_requested());
      if (in.paused) ++paused_gate_outputs;
      if (in.paused != last_paused) {
        std::cout << "  t=" << scenario_s << " s: gate " << (in.paused ? "paused" : "resumed") << std::endl;
        output.trace("G", t, {in.paused ? 1.0 : 0.0});
        last_paused = in.paused;
      }
      ++gate_outputs;
      mrm.on_gate_output(gated);
      command.acceleration = gated.longitudinal.acceleration;
      command.steering_angle = gated.lateral.steering_tire_angle;
      ego.apply(command);
      output.write(gated, TOPIC_CONTROL, t);
      output.trace("C", t, {command.acceleration, command.steering_angle});
      // control_validator on every gate output
      lockstep_runner::ControlValidationInputs validation_input;
      validation_input.control_cmd = gated;
      validation_input.predicted = mpc_predicted;
      validation_input.reference = last_planning_trajectory;
      validation_input.kinematics = to_odometry(state, stamp);
      validation_input.acceleration = *planning_inputs.acceleration;
      if (timings.timed("control_validator", [&] { return validation.validate(timeline.ros_time(t), validation_input); })) {
        ++validations;
        const auto diagnostics = validation.diagnostics(timeline.ros_time(t));
        output.write(diagnostics, TOPIC_DIAGNOSTICS, t);
        mrm.report(timeline.ros_time(t), diagnostics);
        std::string errors;
        for (const auto & status : diagnostics.status) {
          if (status.level >= diagnostic_msgs::msg::DiagnosticStatus::ERROR) {
            ++control_error_counts[status.name];
            errors += (errors.empty() ? "" : ",") + status.name;
          }
        }
        if (!errors.empty()) output.trace_text("V", t, errors);
      }
    }

    // 6. the system side: diag graph, then mrm_handler (10 Hz)
    if (system.due(t)) {
      timings.timed("mrm", [&] {
        mrm.update_graph(timeline.ros_time(t));
        mrm.update_handler(timeline.ros_time(t), OperationModeState::AUTONOMOUS, true, state.longitudinal_velocity);
        return 0;
      });
      ++mrm_ticks;
      const auto & mrm_state = mrm.mrm_state();
      output.write(mrm_state, TOPIC_MRM_STATE, t);
      output.write(mrm_state, TOPIC_SYSTEM_MRM_STATE, t);
      if (mrm_state.state == MrmState::MRM_OPERATING) ++mrm_operating_ticks;
      if (mrm_state.state != last_mrm_state) {
        if (mrm_state.state == MrmState::MRM_OPERATING) ++mrm_entries;
        std::cout << "  t=" << scenario_s << " s: MRM state " << static_cast<int>(mrm_state.state) << " behavior "
                  << static_cast<int>(mrm_state.behavior) << std::endl;
        output.trace("X", t, {static_cast<double>(mrm_state.state), static_cast<double>(mrm_state.behavior)});
        last_mrm_state = mrm_state.state;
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
  settle_prediction();

  if (interpreter->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    interpreter->deactivate();
  }
  if (!fs::exists(junit_dir / "result.junit.xml")) {
    write_junit(osc.string(), junit_dir, common::junit::Error("lockstep_runner", "the run left no result: " + end));
  }
  const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_begin).count();
  output.finish();
  std::cout << "end: " << end << " at sim " << static_cast<double>(t) * 1e-9 << " s, wall " << wall_s << " s\n"
            << "frames " << frames << ", plans " << plans << " (trajectories " << trajectories << ", skipped cycles "
            << skipped_cycles << "), controls " << controls << "\n"
            << "modifier runs " << modifier_runs << ", MPPI modified " << mppi_cycles << " cycles, modified by:"
            << [&] {
                 std::ostringstream text;
                 for (const auto & [name, count] : modified_counts) text << ' ' << name << ' ' << count;
                 return text.str();
               }()
            << "\nselector cycles " << selector_cycles << " (fallback " << fallbacks << "), trajectories "
            << selector_outputs << ", cycles with an ERROR status " << selector_error_cycles << ":"
            << [&] {
                 std::ostringstream text;
                 for (const auto & [name, count] : error_counts) text << ' ' << name << ' ' << count;
                 return text.str();
               }()
            << "\nselected generator:"
            << [&] {
                 std::ostringstream text;
                 for (const auto & [name, count] : selected_counts) text << ' ' << name << ' ' << count;
                 return text.str();
               }()
#ifdef LR_SAFETY_PLANNER
            << (safety_planner
                  ? "\nsafety planner cycles " + std::to_string(safety_planner_cycles) + ", published " +
                      std::to_string(safety_planner_published) + " (normal " + std::to_string(safety_planner_normal) +
                      ", cautious " + std::to_string(safety_planner_cautious) + "), selections on its arrival " +
                      std::to_string(safety_planner_backup_selections) +
                      (safety_planner_died.empty() ? std::string() : ", died: " + safety_planner_died)
                  : std::string("\nsafety planner off"))
#endif
            << "\nMPPI nominal seed (source/mpc status, from the modifier's diagnostics):"
            << [&] {
                 std::ostringstream text;
                 for (const auto & [name, count] : mppi_seed_counts) text << ' ' << name << ' ' << count;
                 return text.str();
               }()
            << "\ngate outputs " << gate_outputs << " (paused " << paused_gate_outputs << "), control validations " << validations << ", control_validator ERROR:"
            << [&] {
                 std::ostringstream text;
                 for (const auto & [name, count] : control_error_counts) text << ' ' << name << ' ' << count;
                 return text.str();
               }()
            << "\nMRM: " << mrm_entries << " entries into MRM_OPERATING, " << mrm_operating_ticks << " of " << mrm_ticks
            << " handler ticks operating"
            << "\nmax |SSv2 time - runner clock| " << max_drift_ns << " ns\n"
            << "ego at end: (" << state.x << ", " << state.y << ") yaw " << state.yaw << " v "
            << state.longitudinal_velocity << "\n"
            << "timing [ms] mean/p95: inference " << (inference_ms.empty() ? 0.0 : std::accumulate(inference_ms.begin(), inference_ms.end(), 0.0) / inference_ms.size())
            << "/" << percentile(inference_ms, 0.95) << ", planner cycle "
            << (planner_ms.empty() ? 0.0 : std::accumulate(planner_ms.begin(), planner_ms.end(), 0.0) / planner_ms.size())
            << "/" << percentile(planner_ms, 0.95) << ", control "
            << (control_ms.empty() ? 0.0 : std::accumulate(control_ms.begin(), control_ms.end(), 0.0) / control_ms.size())
            << "/" << percentile(control_ms, 0.95) << "\n"
            << timings.report() << " mcap write " << output.write_timing() << "\n"
            << "threads " << thread_names() << std::endl;
  return exit_code;
}
}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  try {
    options = parse(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "lockstep_runner: " << error.what() << std::endl;
    return ERROR;
  }
  // No global ROS arguments: each node gets only its own parameter files.
  rclcpp::init(1, argv);
  int code = ERROR;
  try {
    code = run(options);
  } catch (const std::exception & error) {
    std::cerr << "lockstep_runner: " << error.what() << std::endl;
    try {
      write_junit(
        (fs::path(options.out) / "scenario.xosc").string(), fs::path(options.out) / "scenario_test_runner",
        common::junit::Error("lockstep_runner", error.what()));
    } catch (const std::exception & nested) {
      std::cerr << "lockstep_runner: no JUnit written: " << nested.what() << std::endl;
    }
    code = ERROR;
  }
  rclcpp::shutdown();
  return code;
}
