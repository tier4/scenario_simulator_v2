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

// What every lockstep runner shares whatever drives the ego: the topic names, the inputs read from a
// window's folder, the bag and trace writer, the JUnit of an end the interpreter does not report, and
// the timing report. Nothing here needs an Autoware component, so lockstep_policy_runner can use it.

#ifndef LOCKSTEP_RUNNER__RUN_SUPPORT_HPP_
#define LOCKSTEP_RUNNER__RUN_SUPPORT_HPP_

#include <lifecycle_msgs/msg/state.hpp>
#include <lockstep_runner/seams.hpp>
#include <nlohmann/json.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <openscenario_interpreter/openscenario_interpreter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <traffic_simulator/utils/junit5.hpp>

#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <traffic_simulator_msgs/msg/entity_status_with_trajectory_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace lockstep_runner::run_support
{
namespace headless = openscenario_interpreter::headless;
namespace fs = std::filesystem;
using autoware_planning_msgs::msg::LaneletRoute;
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

constexpr const char * EGO_NAME = "ego";
// SSv2's simulation time and the runner's clock may differ by the rounding of its double sum.
constexpr Nanoseconds MAX_CLOCK_DRIFT_NS = 1000;

inline nlohmann::json read_json(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot read " + path);
  }
  return nlohmann::json::parse(file);
}

// route.json as psim's set_route.py dumps it from the recording (the route in force at the
// switch), as the LaneletRoute the mission planner publishes once set_lanelet_route takes it.
inline LaneletRoute read_route(const std::string & path, const builtin_interfaces::msg::Time & stamp)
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

// The lanelet2 map of the scenario: <RoadNetwork><LogicFile filepath="<map folder>"/>, whose
// lanelet2_map.osm map_loader loads (psim's launch passes the folder as map_path).
inline std::string scenario_lanelet2_map(const std::string & osc_path)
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

inline builtin_interfaces::msg::Time to_stamp(Nanoseconds ros_time_ns)
{
  return rclcpp::Time(ros_time_ns, RCL_ROS_TIME);
}

inline Nanoseconds next_due(const Schedule & s, Nanoseconds after)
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

inline Odometry to_odometry(const EgoState & ego, const builtin_interfaces::msg::Time & stamp)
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

inline traffic_simulator_msgs::msg::EntityStatusWithTrajectoryArray entity_status(double scenario_s)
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
inline void write_junit(const std::string & osc_path, const fs::path & directory, const common::junit::Error & error)
{
  common::JUnit5 results;
  results.name = fs::path(osc_path).parent_path().parent_path().string();
  const auto suite = fs::path(osc_path).parent_path().filename().string();
  const auto name = fs::path(osc_path).stem().string();
  results.testsuite(suite).testcase(name).error.push_back(error);
  fs::create_directories(directory);
  results.write_to((directory / "result.junit.xml").c_str(), "  ");
}

inline std::string thread_names()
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

inline double percentile(std::vector<double> values, double q)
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

// The headless SSv2 on this scenario, configured and activated, at scenario time 0 (not stepped yet).
inline std::shared_ptr<openscenario_interpreter::Interpreter> start_interpreter(
  const fs::path & osc, Nanoseconds frame_period, const fs::path & junit_dir)
{
  rclcpp::NodeOptions interpreter_options;
  interpreter_options.append_parameter_override("osc_path", osc.string());
  interpreter_options.append_parameter_override("local_frame_rate", 1e9 / static_cast<double>(frame_period));
  interpreter_options.append_parameter_override("local_real_time_factor", 1.0);
  interpreter_options.append_parameter_override("output_directory", junit_dir.string());
  interpreter_options.append_parameter_override("headless", true);
  interpreter_options.append_parameter_override("consider_pose_by_road_slope", false);
  auto interpreter = std::make_shared<openscenario_interpreter::Interpreter>(interpreter_options);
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
  return interpreter;
}

// The recorded ego at a frame of the preroll: pose, speed and acceleration at t, the steering angle at
// the end of the coming step (t + frame), as SSv2 looks them up.
template <typename BagEgo>
EgoState recorded_state(const BagEgo & bag_ego, Nanoseconds scenario_t, Nanoseconds frame_period)
{
  auto now = bag_ego(scenario_t);
  const auto ahead = bag_ego(scenario_t + frame_period);
  if (!now || !ahead) {
    throw std::runtime_error("the bag has no ego odometry for the preroll");
  }
  now->steering_angle = ahead->steering_angle;
  return *now;
}

enum Exit { PASS = 0, FAILURE = 1, ERROR = 2, TIMEOUT = 3 };
}  // namespace lockstep_runner::run_support

#endif  // LOCKSTEP_RUNNER__RUN_SUPPORT_HPP_
