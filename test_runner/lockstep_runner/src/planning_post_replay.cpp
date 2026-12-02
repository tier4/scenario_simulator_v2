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

// Replays a psim recording into the planning stages after the ML planner, built as the runner builds
// them (planning.hpp: TrajectoryModifierStage, TrajectorySelectorStage; the map from the bag's
// /map/vector_map), and compares them with what psim published.
//
//   lockstep_planning_post_replay --bag <rosbag2 dir> --config <autoware_launch config>
//     --vehicle-info <vehicle_info.param.yaml> --simulator-model <simulator_model.param.yaml>
//     [--selector-input psim|ours] [--mppi on|off] [--input-shift-ms <ms>] [--csv <out.csv>]
//
// The modifier runs on each recorded ML planner output (/planning/generator/diffusion_planner/
// candidate_trajectories) at its log time, with the latest input of each topic received by then (the
// node's polling subscriptions keep the latest message): odometry, acceleration, steering, psim's
// PredictedObjects (/perception/object_recognition/objects), tracked objects, route, traffic signals.
// Its output is compared, by the candidate's header stamp, with psim's /planning/generator/
// candidate_trajectories. MPPI is off by default (mppi_optimizer.enabled false); the cycles where psim's
// MPPI changed the trajectory (it published ~/debug/mppi/optimized_trajectory) are counted apart.
//
// The selector runs on each generative message: psim's recorded modifier output (--selector-input psim,
// the default, to compare the selector alone) or ours. Between them its fallback timer runs every
// fallback_period. Its /planning/trajectory is compared with psim's first one logged after the trigger
// (within 30 ms), and the level of each status it reports with the level psim's /diagnostics carried
// for "trajectory_selector_node: <status>" just after that output.

#include "param_io.hpp"
#include "planning.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

#include <autoware_internal_planning_msgs/msg/candidate_trajectories.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace
{
using Nanoseconds = std::int64_t;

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
using autoware_internal_planning_msgs::msg::CandidateTrajectories;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;

const std::string t_ml = "/planning/generator/diffusion_planner/candidate_trajectories",
                  t_mod = "/planning/generator/candidate_trajectories", t_sel = "/planning/trajectory",
                  t_diag = "/diagnostics",
                  t_mppi = "/planning/trajectory_generator/trajectory_modifier/debug/mppi/optimized_trajectory",
                  t_kin = "/localization/kinematic_state", t_acc = "/localization/acceleration",
                  t_steer = "/vehicle/status/steering_status", t_pred = "/perception/object_recognition/objects",
                  t_obj = "/perception/object_recognition/tracking/objects",
                  t_tl = "/perception/traffic_light_recognition/traffic_signals",
                  t_route = "/planning/mission_planning/route", t_map = "/map/vector_map";
const std::string selector_prefix = "trajectory_selector_node: ";

template <typename T>
T deserialize(const rclcpp::SerializedMessage & serialized)
{
  T message;
  rclcpp::Serialization<T>().deserialize_message(&serialized, &message);
  return message;
}

Nanoseconds ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<Nanoseconds>(t.sec) * 1'000'000'000LL + t.nanosec;
}

struct Message
{
  Nanoseconds log;
  std::string topic;
  std::shared_ptr<rclcpp::SerializedMessage> data;
};

struct PointsDiff
{
  double xy = 0.0, v = 0.0;
  bool size_differs = false;
};

PointsDiff diff(const std::vector<TrajectoryPoint> & a, const std::vector<TrajectoryPoint> & b)
{
  PointsDiff d;
  d.size_differs = a.size() != b.size();
  for (size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
    d.xy = std::max(d.xy, std::hypot(a[i].pose.position.x - b[i].pose.position.x, a[i].pose.position.y - b[i].pose.position.y));
    d.v = std::max(d.v, static_cast<double>(std::abs(a[i].longitudinal_velocity_mps - b[i].longitudinal_velocity_mps)));
  }
  return d;
}

struct Stats
{
  std::string name;
  double threshold;
  std::vector<std::pair<double, double>> values;
  void add(double t, double v) { values.emplace_back(t, v); }
  void print() const
  {
    if (values.empty()) {
      std::printf("  %-38s no pairs\n", name.c_str());
      return;
    }
    std::vector<double> v;
    for (const auto & x : values) v.push_back(x.second);
    std::sort(v.begin(), v.end());
    const auto worst = *std::max_element(values.begin(), values.end(), [](const auto & a, const auto & b) { return a.second < b.second; });
    const auto exact = std::count(v.begin(), v.end(), 0.0);
    const auto over = std::count_if(v.begin(), v.end(), [&](double x) { return x > threshold; });
    std::printf(
      "  %-38s n %zu, exact %ld, median %.3g, p90 %.3g, max %.4g at %.3f s, over %g: %ld\n", name.c_str(), v.size(),
      static_cast<long>(exact), v[v.size() / 2], v[v.size() * 9 / 10], worst.second, worst.first, threshold,
      static_cast<long>(over));
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  std::string bag, config, vehicle_info, simulator_model, csv, selector_input = "psim", mppi = "off";
  Nanoseconds input_shift = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto value = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--bag") bag = value();
    else if (a == "--config") config = value();
    else if (a == "--vehicle-info") vehicle_info = value();
    else if (a == "--simulator-model") simulator_model = value();
    else if (a == "--csv") csv = value();
    else if (a == "--selector-input") selector_input = value();
    else if (a == "--mppi") mppi = value();
    else if (a == "--input-shift-ms") input_shift = static_cast<Nanoseconds>(std::stod(value()) * 1e6);
  }
  if (bag.empty() || config.empty() || vehicle_info.empty() || simulator_model.empty()) {
    std::fprintf(stderr, "usage: lockstep_planning_post_replay --bag <dir> --config <dir> --vehicle-info <yaml> --simulator-model <yaml>\n");
    return 2;
  }
  rclcpp::init(1, argv);

  // --- The recording ---
  rosbag2_cpp::Reader reader;
  reader.open(bag);
  const Nanoseconds bag_start = reader.get_metadata().starting_time.time_since_epoch().count();
  rosbag2_storage::StorageFilter filter;
  filter.topics = {t_ml, t_mod, t_sel, t_diag, t_mppi, t_kin, t_acc, t_steer, t_pred, t_obj, t_tl, t_route, t_map};
  reader.set_filter(filter);
  std::vector<Message> messages;
  std::optional<autoware_map_msgs::msg::LaneletMapBin> map_bin;
  while (reader.has_next()) {
    const auto m = reader.read_next();
    auto data = std::make_shared<rclcpp::SerializedMessage>(*m->serialized_data);
    if (m->topic_name == t_map) {
      map_bin = deserialize<autoware_map_msgs::msg::LaneletMapBin>(*data);
      continue;
    }
    Nanoseconds key = log_time(*m);
    const bool is_input = m->topic_name == t_kin || m->topic_name == t_acc || m->topic_name == t_steer ||
                          m->topic_name == t_pred || m->topic_name == t_obj || m->topic_name == t_tl ||
                          m->topic_name == t_route;
    if (is_input) key -= input_shift;
    messages.push_back({key, m->topic_name, data});
  }
  std::stable_sort(messages.begin(), messages.end(), [](const Message & a, const Message & b) { return a.log < b.log; });
  if (!map_bin || messages.empty()) {
    std::fprintf(stderr, "the bag has no %s\n", t_map.c_str());
    return 1;
  }
  const Nanoseconds origin = messages.front().log;
  const auto seconds = [&](Nanoseconds t) { return static_cast<double>(t - origin) * 1e-9; };
  std::printf("time origin: the first message read, bag start + %.3f s\n", static_cast<double>(origin - bag_start) * 1e-9);

  // psim's outputs, indexed.
  std::map<Nanoseconds, std::pair<Nanoseconds, CandidateTrajectories>> psim_mod;  // candidate stamp -> (log, msg)
  std::vector<std::pair<Nanoseconds, Trajectory>> psim_sel;                       // by log
  std::map<Nanoseconds, Trajectory> psim_sel_by_stamp;
  std::vector<Nanoseconds> psim_mppi_logs;
  std::map<std::string, std::vector<std::pair<Nanoseconds, std::int8_t>>> psim_status;  // status -> (log, level)
  std::optional<autoware_planning_msgs::msg::LaneletRoute> first_route;
  for (const auto & m : messages) {
    if (m.topic == t_mod) {
      const auto c = deserialize<CandidateTrajectories>(*m.data);
      if (!c.candidate_trajectories.empty()) psim_mod[ns(c.candidate_trajectories.front().header.stamp)] = {m.log, c};
    } else if (m.topic == t_sel) {
      psim_sel.emplace_back(m.log, deserialize<Trajectory>(*m.data));
      psim_sel_by_stamp[ns(psim_sel.back().second.header.stamp)] = psim_sel.back().second;
    } else if (m.topic == t_mppi) {
      psim_mppi_logs.push_back(m.log);
    } else if (m.topic == t_diag) {
      const auto array = deserialize<diagnostic_msgs::msg::DiagnosticArray>(*m.data);
      for (const auto & s : array.status) {
        if (s.name.rfind(selector_prefix, 0) == 0) {
          psim_status[s.name.substr(selector_prefix.size())].emplace_back(m.log, static_cast<std::int8_t>(s.level));
        }
      }
    } else if (m.topic == t_route && !first_route) {
      first_route = deserialize<autoware_planning_msgs::msg::LaneletRoute>(*m.data);
    }
  }
  if (!first_route) {
    std::fprintf(stderr, "the bag has no route\n");
    return 1;
  }

  // --- The stages, as the runner builds them ---
  std::vector<std::string> extra;
  if (mppi == "off") extra = {"-p", "mppi_optimizer.enabled:=false"};
  lockstep_runner::TrajectoryModifierStage modifier(
    lockstep_runner::modifier_param_files(config, simulator_model), *map_bin, origin, extra);
  std::printf("modifier plugins:");
  for (const auto & name : modifier.plugin_names()) std::printf(" %s", name.c_str());
  std::printf("; mppi_optimizer.enabled %d\n", modifier.node()->get_parameter("mppi_optimizer.enabled").as_bool());
  std::optional<lockstep_runner::TrajectorySelectorStage> selector;

  // --- The loop ---
  std::ofstream out;
  if (!csv.empty()) {
    out.open(csv);
    out << "kind,t,mod_xy,mod_v,psim_mppi,sel_xy,sel_v,sel_matched,status_diffs,our_errors,psim_errors,changed\n";
  }
  Stats mod_xy{"modifier xy [m] (psim MPPI idle)", 1e-3}, mod_v{"modifier velocity [m/s] (psim MPPI idle)", 1e-3},
    mod_xy_mppi{"modifier xy [m] (psim MPPI active)", 1e-3}, sel_xy{"selector /planning/trajectory xy [m]", 1e-3},
    sel_v{"selector /planning/trajectory velocity [m/s]", 1e-3},
    sel_stamp_xy{"selector xy [m], paired by header stamp", 1e-3},
    mod_xy_changed{"modifier xy [m], MPPI idle, changed by a plugin", 1e-3};
  int sel_stamp_unmatched = 0, sel_passthrough = 0, mod_changed_ours = 0, mod_changed_psim = 0;
  int mod_runs = 0, mod_unmatched = 0, mod_skipped = 0, mppi_cycles = 0, sel_runs = 0, sel_unmatched = 0,
      sel_no_output_ours = 0, fallbacks = 0, status_cycles = 0, status_cycles_differ = 0;
  std::map<std::string, int> our_error_count, psim_error_count, status_differ_count;
  std::vector<std::string> first_status_diffs;
  std::map<std::string, int> modified_by;
  lockstep_runner::PlanningInputs inputs;
  std::optional<Nanoseconds> fallback_due;
  size_t mppi_index = 0;

  const auto run_selector = [&](Nanoseconds now, const CandidateTrajectories * generative) {
    if (!selector) {
      selector.emplace(lockstep_runner::selector_param_files(config, vehicle_info), *map_bin, *first_route, now);
    }
    const auto verdict = generative ? selector->on_generative(*generative, inputs, now) : selector->on_fallback(inputs, now);
    if (!generative) ++fallbacks;
    if (!verdict.validated) return;
    ++sel_runs;
    // psim's output: the first /planning/trajectory logged after the trigger, within 30 ms.
    const auto it = std::lower_bound(psim_sel.begin(), psim_sel.end(), now, [](const auto & a, Nanoseconds t) { return a.first < t; });
    const bool matched = it != psim_sel.end() && it->first - now < 30'000'000;
    double xy = -1, v = -1;
    if (!verdict.trajectory) ++sel_no_output_ours;
    if (matched && verdict.trajectory) {
      const auto d = diff(verdict.trajectory->points, it->second.points);
      xy = d.xy;
      v = d.v;
      sel_xy.add(seconds(now), xy);
      sel_v.add(seconds(now), v);
    }
    if (!matched) ++sel_unmatched;
    // Paired by the trajectory's header stamp instead (the adapter keeps the candidate's).
    if (verdict.trajectory) {
      const auto st = psim_sel_by_stamp.find(ns(verdict.trajectory->header.stamp));
      if (st == psim_sel_by_stamp.end()) {
        ++sel_stamp_unmatched;
      } else {
        const auto d = diff(verdict.trajectory->points, st->second.points);
        sel_stamp_xy.add(seconds(now), d.xy);
        if (generative && verdict.trajectory && !generative->candidate_trajectories.empty()) {
          // Whether the selected trajectory is a candidate's points unchanged.
          for (const auto & c : generative->candidate_trajectories) {
            if (diff(c.points, verdict.trajectory->points).xy == 0.0 && c.points.size() == verdict.trajectory->points.size()) {
              ++sel_passthrough;
              break;
            }
          }
        }
      }
    }
    // Status levels: psim's latest report of each status at the output (or the trigger + 30 ms).
    const Nanoseconds at = matched ? it->first + 5'000'000 : now + 30'000'000;
    int differs = 0;
    std::string ours_err, psim_err;
    for (const auto & [name, level] : verdict.statuses) {
      if (level >= 2) {
        ++our_error_count[name];
        ours_err += name + ";";
      }
      const auto ps = psim_status.find(name);
      if (ps == psim_status.end()) continue;
      const auto pit = std::upper_bound(ps->second.begin(), ps->second.end(), at, [](Nanoseconds t, const auto & e) { return t < e.first; });
      if (pit == ps->second.begin()) continue;
      const auto psim_level = std::prev(pit)->second;
      if (psim_level >= 2) psim_err += name + ";";
      if ((psim_level >= 2) != (level >= 2)) {
        ++differs;
        ++status_differ_count[name];
        if (first_status_diffs.size() < 8) {
          first_status_diffs.push_back(
            std::to_string(seconds(now)).substr(0, 7) + " s " + name + ": psim " + std::to_string(psim_level) + ", ours " + std::to_string(level));
        }
      }
    }
    ++status_cycles;
    if (differs) ++status_cycles_differ;
    if (out.is_open()) {
      out << (generative ? "selector" : "fallback") << ',' << seconds(now) << ",,,," << xy << ',' << v << ',' << matched << ','
          << differs << ',' << ours_err << ',' << psim_err << '\n';
    }
  };

  for (const auto & m : messages) {
    // The selector's fallback timer, between messages.
    while (selector && fallback_due && *fallback_due <= m.log) {
      run_selector(*fallback_due, nullptr);
      *fallback_due += selector->fallback_period_ns();
    }
    const auto & topic = m.topic;
    if (topic == t_kin) inputs.odometry = std::make_shared<const nav_msgs::msg::Odometry>(deserialize<nav_msgs::msg::Odometry>(*m.data));
    else if (topic == t_acc) inputs.acceleration = std::make_shared<const geometry_msgs::msg::AccelWithCovarianceStamped>(deserialize<geometry_msgs::msg::AccelWithCovarianceStamped>(*m.data));
    else if (topic == t_steer) inputs.steering = std::make_shared<const autoware_vehicle_msgs::msg::SteeringReport>(deserialize<autoware_vehicle_msgs::msg::SteeringReport>(*m.data));
    else if (topic == t_pred) inputs.predicted_objects = std::make_shared<const autoware_perception_msgs::msg::PredictedObjects>(deserialize<autoware_perception_msgs::msg::PredictedObjects>(*m.data));
    else if (topic == t_obj) inputs.tracked_objects = std::make_shared<const autoware_perception_msgs::msg::TrackedObjects>(deserialize<autoware_perception_msgs::msg::TrackedObjects>(*m.data));
    else if (topic == t_tl) inputs.traffic_signals = std::make_shared<const autoware_perception_msgs::msg::TrafficLightGroupArray>(deserialize<autoware_perception_msgs::msg::TrafficLightGroupArray>(*m.data));
    else if (topic == t_route) inputs.route = std::make_shared<const autoware_planning_msgs::msg::LaneletRoute>(deserialize<autoware_planning_msgs::msg::LaneletRoute>(*m.data));
    else if (topic == t_ml) {
      const auto candidates = deserialize<CandidateTrajectories>(*m.data);
      if (candidates.candidate_trajectories.empty()) continue;
      const auto result = modifier.process(candidates, inputs, m.log);
      ++mod_runs;
      if (!result.published) {
        ++mod_skipped;
        continue;
      }
      for (const auto & name : result.modified) ++modified_by[name];
      const auto stamp = ns(candidates.candidate_trajectories.front().header.stamp);
      const auto it = psim_mod.find(stamp);
      double xy = -1, v = -1;
      bool psim_mppi = false, changed = false;
      if (it == psim_mod.end()) {
        ++mod_unmatched;
      } else {
        // psim's MPPI changed this cycle if it published its optimized trajectory between the input and the output.
        while (mppi_index < psim_mppi_logs.size() && psim_mppi_logs[mppi_index] < m.log) ++mppi_index;
        psim_mppi = mppi_index < psim_mppi_logs.size() && psim_mppi_logs[mppi_index] <= it->second.first;
        if (psim_mppi) ++mppi_cycles;
        const auto d = diff(result.output.candidate_trajectories.front().points, it->second.second.candidate_trajectories.front().points);
        xy = d.xy;
        v = d.v;
        (psim_mppi ? mod_xy_mppi : mod_xy).add(seconds(m.log), xy);
        // Cycles where some plugin changed the candidate, on either side (the rest are a pass-through).
        const bool ours_changed = !result.modified.empty();
        const auto pd = diff(candidates.candidate_trajectories.front().points, it->second.second.candidate_trajectories.front().points);
        const bool psim_changed = pd.xy > 0.0 || pd.v > 0.0 || pd.size_differs;
        changed = ours_changed || psim_changed;
        if (!psim_mppi && changed) {
          mod_xy_changed.add(seconds(m.log), std::max(xy, d.v));
          mod_changed_ours += ours_changed;
          mod_changed_psim += psim_changed;
        }
        if (!psim_mppi) mod_v.add(seconds(m.log), v);
      }
      if (out.is_open()) out << "modifier," << seconds(m.log) << ',' << xy << ',' << v << ',' << psim_mppi << ",,,,,,," << changed << "\n";
      if (selector_input == "ours") {
        run_selector(m.log, &result.output);
        fallback_due = m.log + selector->fallback_period_ns();
      }
    } else if (topic == t_mod && selector_input == "psim") {
      const auto candidates = deserialize<CandidateTrajectories>(*m.data);
      run_selector(m.log, &candidates);
      fallback_due = m.log + selector->fallback_period_ns();
    }
  }

  std::printf(
    "modifier: %d runs, %d skipped, %d with no psim output of that stamp, psim MPPI active in %d; modified by:", mod_runs,
    mod_skipped, mod_unmatched, mppi_cycles);
  for (const auto & [name, count] : modified_by) std::printf(" %s %d", name.c_str(), count);
  std::printf("\n");
  mod_xy.print();
  mod_v.print();
  mod_xy_mppi.print();
  std::printf("  changed by a plugin (MPPI idle): ours %d cycles, psim %d cycles; xy or velocity:\n", mod_changed_ours, mod_changed_psim);
  mod_xy_changed.print();
  std::printf(
    "selector (input: %s): %d validated cycles (%d fallbacks run), %d with no psim output within 30 ms, %d without a "
    "trajectory of ours\n",
    selector_input.c_str(), sel_runs, fallbacks, sel_unmatched, sel_no_output_ours);
  sel_xy.print();
  sel_v.print();
  std::printf("  paired by header stamp: %d of ours have no psim trajectory of that stamp; %d selected trajectories are a candidate unchanged\n",
    sel_stamp_unmatched, sel_passthrough);
  sel_stamp_xy.print();
  std::printf("selector statuses: %d of %d cycles differ from psim at the ERROR line\n", status_cycles_differ, status_cycles);
  std::set<std::string> names;
  for (const auto & [n, c] : our_error_count) names.insert(n);
  for (const auto & [n, v] : psim_status) {
    for (const auto & e : v) {
      if (e.second >= 2) ++psim_error_count[n];
    }
    names.insert(n);
  }
  for (const auto & n : names) {
    if (!our_error_count.count(n) && !psim_error_count.count(n) && !status_differ_count.count(n)) continue;
    std::printf(
      "  %-60s ERROR ours %d cycles, psim %d reports, cycles differing %d\n", n.c_str(), our_error_count[n],
      psim_error_count[n], status_differ_count[n]);
  }
  for (const auto & s : first_status_diffs) std::printf("  differs: %s\n", s.c_str());
  rclcpp::shutdown();
  return 0;
}
