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
//     --vehicle-info <vehicle_info.param.yaml> [--csv <out.csv>] [--predicted-offset <m>]
//
// --predicted-offset shifts every predicted trajectory point to its left by that many metres: with
// the real map, it shows the boundary departure check firing.

#include "lockstep_runner/control.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{
using lockstep_runner::Nanoseconds;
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

int main(int argc, char ** argv)
{
  std::string bag, config, vehicle_info, csv;
  double predicted_offset = 0.0;
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--bag") bag = argv[++i];
    else if (a == "--config") config = argv[++i];
    else if (a == "--vehicle-info") vehicle_info = argv[++i];
    else if (a == "--csv") csv = argv[++i];
    else if (a == "--predicted-offset") predicted_offset = std::stod(argv[++i]);
  }
  if (bag.empty() || config.empty() || vehicle_info.empty()) {
    std::fprintf(stderr, "usage: lockstep_control_replay --bag <dir> --config <dir> --vehicle-info <file>\n");
    return 2;
  }
  rclcpp::init(1, argv);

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
    const Nanoseconds now = m->time_stamp;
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
