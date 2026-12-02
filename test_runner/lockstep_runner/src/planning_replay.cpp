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

// Replays a psim recording into the ml_planner built as the runner builds it (MLPlannerCore with the
// runner's parameter reading, the map from the bag's /map/vector_map) and compares its outputs with
// what psim's ml_planner_node published.
//
//   lockstep_planning_replay --bag <rosbag2 dir> --planner-param <ml_planner.param.yaml>
//     --vehicle-info <vehicle_info.param.yaml> --model-dir <dir> [--csv <out.csv>]
//     [--queue latest|all] [--input-time log|stamp] [--ticks psim|grid] [--repeat]
//     [--same-stamp-signals as-recorded|full-first|empty-first] [--input-shift-ms <ms>]
//     [--steering-shift-ms <ms>]
//
// --input-shift-ms takes the log times that much earlier: the node reads its inputs after taking the
// cycle's start time, and the recorder receives after the node. --steering-shift-ms does it for the
// steering and turn indicator reports only.
//
// The node's timer (MLPlanner::on_timer) runs at the times psim's ran: the start of each cycle that
// published, from ~/debug/processing_time_ms (its stamp is the end of the cycle, its value the cycle's
// length), and 100 ms steps across the gaps (cycles that published nothing still take their inputs).
// --ticks grid uses a 100 ms grid with the same phase instead.
//
// At each tick the inputs received by then (their log time, or with --input-time stamp their header
// stamp) are taken as the node takes them:
//   --queue latest (the default): the node's subscriptions are InterProcessPollingSubscriber<All>
//     with the default QoS{1} (keep last 1), so each take returns only the newest message since the
//     previous one (traffic signals: QoS{10}, the newest 10). The route is a Newest subscriber.
//   --queue all: every message since the previous tick, as the runner hands them over.
// The outputs compared, by frame time (the stamp of the newest odometry, which every output carries):
//   ~/debug/optimization/raw_trajectory, ~/output/trajectory and ~/output/trajectories (the
//   candidates, /planning/generator/diffusion_planner/candidate_trajectories).
// --repeat runs the inference twice on each input and reports the largest difference of the two model
// outputs (the engine's own run-to-run determinism).

#include "param_io.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware/ml_planner/ml_planner_core.hpp>
#include <autoware/ml_planner/preprocessing/preprocessing_utils.hpp>
#include <autoware/ml_planner/utils/model_metadata.hpp>
#include <autoware/ml_planner/utils/object_remap.hpp>
#include <autoware/ml_planner/utils/utils.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

#include <autoware_internal_planning_msgs/msg/candidate_trajectories.hpp>
#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

namespace
{
namespace fs = std::filesystem;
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
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using autoware_vehicle_msgs::msg::SteeringReport;
#ifdef LR_ML_PLANNER_ACCEL
using geometry_msgs::msg::AccelWithCovarianceStamped;
#endif
using autoware_vehicle_msgs::msg::TurnIndicatorsReport;
using nav_msgs::msg::Odometry;

const std::string P = "/planning/trajectory_generator/neural_network_based_planner/ml_planner_node/";
const std::string t_out = P + "output/trajectory", t_raw = P + "debug/optimization/raw_trajectory",
                  t_pt = P + "debug/processing_time_ms",
                  t_cand = "/planning/generator/diffusion_planner/candidate_trajectories",
                  t_kin = "/localization/kinematic_state", t_obj = "/perception/object_recognition/tracking/objects",
                  t_steer = "/vehicle/status/steering_status", t_turn = "/vehicle/status/turn_indicators_status",
                  t_tl = "/perception/traffic_light_recognition/traffic_signals",
                  t_route = "/planning/mission_planning/route", t_map = "/map/vector_map",
                  t_tl_debug = "/planning/scenario_planning/lane_driving/behavior_planning/debug/traffic_signal",
                  t_pred = P + "output/predicted_objects";
#ifdef LR_ML_PLANNER_ACCEL
// The node's postprocessing takes the measured acceleration: the last one it received.
const std::string t_acc = "/localization/acceleration";
#endif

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

struct Input
{
  Nanoseconds key;
  std::string topic;
  std::shared_ptr<rclcpp::SerializedMessage> message;
};

// The difference of two trajectories, point by point over the common length.
struct TrajectoryDiff
{
  double max_xy = 0.0, max_v = 0.0;
  bool size_differs = false;
};

TrajectoryDiff diff(const Trajectory & a, const Trajectory & b)
{
  TrajectoryDiff d;
  d.size_differs = a.points.size() != b.points.size();
  const auto n = std::min(a.points.size(), b.points.size());
  for (size_t i = 0; i < n; ++i) {
    const auto & p = a.points[i].pose.position;
    const auto & q = b.points[i].pose.position;
    d.max_xy = std::max(d.max_xy, std::hypot(p.x - q.x, p.y - q.y));
    d.max_v = std::max(
      d.max_v, static_cast<double>(std::abs(a.points[i].longitudinal_velocity_mps - b.points[i].longitudinal_velocity_mps)));
  }
  return d;
}

Trajectory as_trajectory(const autoware_internal_planning_msgs::msg::CandidateTrajectory & c)
{
  Trajectory t;
  t.header = c.header;
  t.points = c.points;
  return t;
}

struct Stats
{
  std::string name;
  double threshold;
  std::vector<std::pair<double, double>> values;  // (t, value)
  void add(double t, double v) { values.emplace_back(t, v); }
  void print() const
  {
    if (values.empty()) {
      std::printf("  %-34s no pairs\n", name.c_str());
      return;
    }
    std::vector<double> v;
    for (const auto & x : values) v.push_back(x.second);
    std::sort(v.begin(), v.end());
    const auto worst = *std::max_element(values.begin(), values.end(), [](const auto & a, const auto & b) { return a.second < b.second; });
    const auto over = std::count_if(v.begin(), v.end(), [&](double x) { return x > threshold; });
    std::printf(
      "  %-34s median %.3g  p90 %.3g  max %.4g at %.3f s, over %g: %ld of %zu\n", name.c_str(), v[v.size() / 2],
      v[v.size() * 9 / 10], worst.second, worst.first, threshold, static_cast<long>(over), v.size());
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  std::string bag, planner_param, vehicle_info_path, model_dir, csv, queue = "latest", input_time = "log",
                                                                    ticks_from = "psim";
  bool repeat = false;
  std::string same_stamp_signals = "as-recorded";
  Nanoseconds input_shift = 0, steering_shift = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto value = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--bag") bag = value();
    else if (a == "--planner-param") planner_param = value();
    else if (a == "--vehicle-info") vehicle_info_path = value();
    else if (a == "--model-dir") model_dir = value();
    else if (a == "--csv") csv = value();
    else if (a == "--queue") queue = value();
    else if (a == "--input-time") input_time = value();
    else if (a == "--ticks") ticks_from = value();
    else if (a == "--repeat") repeat = true;
    else if (a == "--same-stamp-signals") same_stamp_signals = value();
    else if (a == "--input-shift-ms") input_shift = static_cast<Nanoseconds>(std::stod(value()) * 1e6);
    else if (a == "--steering-shift-ms") steering_shift = static_cast<Nanoseconds>(std::stod(value()) * 1e6);
  }
  if (bag.empty() || planner_param.empty() || vehicle_info_path.empty() || model_dir.empty()) {
    std::fprintf(stderr, "usage: lockstep_planning_replay --bag <dir> --planner-param <yaml> --vehicle-info <yaml> --model-dir <dir>\n");
    return 2;
  }
  rclcpp::init(1, argv);

  // --- The recording ---
  rosbag2_cpp::Reader reader;
  reader.open(bag);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {t_out, t_raw, t_pt, t_cand, t_kin, t_obj, t_steer, t_turn, t_tl, t_route, t_map, t_tl_debug, t_pred};
#ifdef LR_ML_PLANNER_ACCEL
  filter.topics.push_back(t_acc);
#endif
  reader.set_filter(filter);
  std::optional<Nanoseconds> origin;
  std::vector<Input> inputs;
  std::shared_ptr<rclcpp::SerializedMessage> map_message;
  std::map<Nanoseconds, Trajectory> psim_out, psim_raw;
  std::map<Nanoseconds, CandidateTrajectories> psim_cand;
  std::vector<Nanoseconds> psim_cycle_starts;
  std::map<Nanoseconds, Nanoseconds> psim_out_log;  // frame -> log time of the trajectory
  std::map<Nanoseconds, autoware_perception_msgs::msg::TrafficLightGroup> psim_tl_by_log;
  std::map<Nanoseconds, autoware_perception_msgs::msg::PredictedObjects> psim_pred;
  Nanoseconds last_log = 0;
  while (reader.has_next()) {
    const auto m = reader.read_next();
    const Nanoseconds log = log_time(*m);
    if (!origin) origin = log;
    last_log = log;
    auto serialized = std::make_shared<rclcpp::SerializedMessage>(*m->serialized_data);
    const auto & topic = m->topic_name;
    if (topic == t_map) {
      map_message = serialized;
    } else if (topic == t_out) {
      const auto t = deserialize<Trajectory>(*serialized);
      psim_out[ns(t.header.stamp)] = t;
      psim_out_log[ns(t.header.stamp)] = log;
    } else if (topic == t_tl_debug) {
      psim_tl_by_log[log] = deserialize<autoware_perception_msgs::msg::TrafficLightGroup>(*serialized);
    } else if (topic == t_pred) {
      const auto o = deserialize<autoware_perception_msgs::msg::PredictedObjects>(*serialized);
      psim_pred[ns(o.header.stamp)] = o;
    } else if (topic == t_raw) {
      const auto t = deserialize<Trajectory>(*serialized);
      psim_raw[ns(t.header.stamp)] = t;
    } else if (topic == t_cand) {
      const auto c = deserialize<CandidateTrajectories>(*serialized);
      if (!c.candidate_trajectories.empty()) psim_cand[ns(c.candidate_trajectories.front().header.stamp)] = c;
    } else if (topic == t_pt) {
      const auto pt = deserialize<autoware_internal_debug_msgs::msg::Float64Stamped>(*serialized);
      psim_cycle_starts.push_back(ns(pt.stamp) - static_cast<Nanoseconds>(std::llround(pt.data * 1e6)));
    } else {
      Nanoseconds key = log - input_shift - ((topic == t_steer || topic == t_turn) ? steering_shift : 0);
      if (input_time == "stamp") {
        if (topic == t_kin) key = ns(deserialize<Odometry>(*serialized).header.stamp);
        else if (topic == t_obj) key = ns(deserialize<TrackedObjects>(*serialized).header.stamp);
        else if (topic == t_steer) key = ns(deserialize<SteeringReport>(*serialized).stamp);
        else if (topic == t_turn) key = ns(deserialize<TurnIndicatorsReport>(*serialized).stamp);
        else if (topic == t_tl) key = ns(deserialize<TrafficLightGroupArray>(*serialized).stamp);
        else if (topic == t_route) key = ns(deserialize<LaneletRoute>(*serialized).header.stamp);
#ifdef LR_ML_PLANNER_ACCEL
        else if (topic == t_acc) key = ns(deserialize<AccelWithCovarianceStamped>(*serialized).header.stamp);
#endif
      }
      inputs.push_back({key, topic, serialized});
    }
  }
  if (same_stamp_signals != "as-recorded") {
    // Traffic signal arrays that share a stamp (two publishers: an empty array and the full one): the
    // core keeps only the first of a stamp, so their order decides. Hand them over together, at the
    // first one's time, full or empty first.
    std::map<Nanoseconds, Nanoseconds> first_key;
    for (const auto & in : inputs) {
      if (in.topic != t_tl) continue;
      const auto stamp = ns(deserialize<TrafficLightGroupArray>(*in.message).stamp);
      auto [it, inserted] = first_key.emplace(stamp, in.key);
      if (!inserted) it->second = std::min(it->second, in.key);
    }
    for (auto & in : inputs) {
      if (in.topic != t_tl) continue;
      const auto m = deserialize<TrafficLightGroupArray>(*in.message);
      const bool empty = m.traffic_light_groups.empty();
      // Order within a group by a sub-nanosecond-free tie-break: full-first puts empties 1 ns later.
      const bool later = same_stamp_signals == "full-first" ? empty : !empty;
      in.key = first_key[ns(m.stamp)] + (later ? 1 : 0);
    }
  }
  std::stable_sort(inputs.begin(), inputs.end(), [](const Input & a, const Input & b) { return a.key < b.key; });
  if (!map_message || psim_cycle_starts.empty()) {
    std::fprintf(stderr, "the bag has no %s or no planner cycles\n", map_message ? t_pt.c_str() : t_map.c_str());
    return 1;
  }
  std::sort(psim_cycle_starts.begin(), psim_cycle_starts.end());

  // --- The ticks ---
  constexpr Nanoseconds period = 100'000'000;
  std::vector<Nanoseconds> phases;
  for (const auto s : psim_cycle_starts) phases.push_back(((s % period) + period) % period);
  std::sort(phases.begin(), phases.end());
  const Nanoseconds phase = phases[phases.size() / 2];
  std::vector<Nanoseconds> ticks;
  const Nanoseconds first_grid = *origin - ((*origin - phase) % period + period) % period + period;
  if (ticks_from == "grid") {
    for (Nanoseconds t = first_grid; t <= last_log; t += period) ticks.push_back(t);
  } else {
    // Back from the first published cycle to the bag's start, then across the gaps.
    for (Nanoseconds t = psim_cycle_starts.front() - period; t >= *origin; t -= period) ticks.push_back(t);
    std::reverse(ticks.begin(), ticks.end());
    for (size_t i = 0; i < psim_cycle_starts.size(); ++i) {
      ticks.push_back(psim_cycle_starts[i]);
      const Nanoseconds next = i + 1 < psim_cycle_starts.size() ? psim_cycle_starts[i + 1] : last_log;
      for (Nanoseconds t = psim_cycle_starts[i] + period; t + period / 2 < next; t += period) ticks.push_back(t);
    }
  }
  {
    // How far psim's cycle starts are from a 100 ms grid.
    Nanoseconds worst = 0;
    for (const auto s : psim_cycle_starts) {
      const Nanoseconds off = ((s - phase) % period + period) % period;
      worst = std::max(worst, std::min(off, period - off));
    }
    std::printf(
      "psim planner cycles: %zu published, phase %.1f ms, farthest from the 100 ms grid %.2f ms; ticks %zu (%s)\n",
      psim_cycle_starts.size(), phase * 1e-6, worst * 1e-6, ticks.size(), ticks_from.c_str());
  }

  // --- The planner, as the runner builds it ---
  const auto planner_map = lockstep_runner::load_param_map(planner_param);
  auto planner_params = lockstep_runner::read_planner_params(planner_map);
  planner_params.base_model_directory = model_dir;
  const bool remap_unsupported_objects =
    lockstep_runner::param_or<bool>(planner_map, "remap_unsupported_objects_to_pedestrian", false);
  const auto vehicle_info = lockstep_runner::read_vehicle_info(lockstep_runner::load_param_map(vehicle_info_path));
  std::printf(
    "vehicle_info: wheel_base_m=%g, front_overhang_m=%g, rear_overhang_m=%g, left_overhang_m=%g, right_overhang_m=%g, "
    "wheel_tread_m=%g; remap_unsupported_objects_to_pedestrian %d\n",
    vehicle_info.wheel_base_m, vehicle_info.front_overhang_m, vehicle_info.rear_overhang_m,
    vehicle_info.left_overhang_m, vehicle_info.right_overhang_m, vehicle_info.wheel_tread_m,
    remap_unsupported_objects);
  autoware::ml_planner::MLPlannerCore core(planner_params, vehicle_info);
  core.update_params(planner_params);
  {
    const auto model_path = (fs::path(planner_params.base_model_directory) / planner_params.onnx_model_filename).string();
    const auto metadata = autoware::ml_planner::utils::load_model_metadata(
      autoware::ml_planner::utils::model_metadata_path(model_path));
    const auto sha256 = autoware::ml_planner::utils::verify_model_sha256(metadata, model_path);
    core.load_model();
    std::printf("Loaded model_path=%s (sha256=%s)\n", model_path.c_str(), sha256.c_str());
  }
  core.set_map(autoware::experimental::lanelet2_utils::from_autoware_map_msgs(
    deserialize<autoware_map_msgs::msg::LaneletMapBin>(*map_message)));
  const unique_identifier_msgs::msg::UUID generator_uuid{};

  // --- The loop ---
  std::ofstream out;
  if (!csv.empty()) {
    out.open(csv);
    out << "t,frame_t,matched,raw_xy,raw_size,out_xy,out_v,cand_n_psim,cand_n_ours,cand_xy,frame_odometry_lag_ms,light_same,agents_same,agents_n_ours\n";
  }
  Stats raw_xy{"raw_trajectory xy [m]", 1e-3}, out_xy{"trajectory xy [m]", 1e-3}, out_v{"trajectory velocity [m/s]", 1e-3},
    cand_xy{"candidates xy [m] (by index)", 1e-3}, repeat_xy{"same input twice: model output max |diff|", 0.0};
  int skipped = 0, published = 0, matched = 0, no_trajectory_ours = 0, cand_count_differs = 0;
  int lights_compared = 0, lights_differ = 0, agents_compared = 0, agents_differ = 0;
  double agents_pred_xy_max = 0.0;
  Stats agent_xy{"agents' current xy [m] (same ids)", 1e-6};
  std::map<std::string, int> skip_reasons;
  std::vector<std::pair<double, std::string>> first_skips;
  size_t next = 0;
  std::vector<std::shared_ptr<const Odometry>> odometry;
  std::vector<std::shared_ptr<const TrackedObjects>> objects;
  std::vector<std::shared_ptr<const TrafficLightGroupArray>> signals;
  std::vector<std::shared_ptr<const TurnIndicatorsReport>> turns;
  std::vector<std::shared_ptr<const SteeringReport>> steering;
  LaneletRoute::ConstSharedPtr route;
#ifdef LR_ML_PLANNER_ACCEL
  double acceleration_mps2 = 0.0;  // the last one received, 0 before there is one
#endif
  std::map<Nanoseconds, bool> ours_frames;
  for (const auto tick : ticks) {
    while (next < inputs.size() && inputs[next].key <= tick) {
      const auto & in = inputs[next++];
      if (in.topic == t_kin) odometry.push_back(std::make_shared<const Odometry>(deserialize<Odometry>(*in.message)));
      else if (in.topic == t_obj) objects.push_back(std::make_shared<const TrackedObjects>(deserialize<TrackedObjects>(*in.message)));
      else if (in.topic == t_tl) signals.push_back(std::make_shared<const TrafficLightGroupArray>(deserialize<TrafficLightGroupArray>(*in.message)));
      else if (in.topic == t_turn) turns.push_back(std::make_shared<const TurnIndicatorsReport>(deserialize<TurnIndicatorsReport>(*in.message)));
      else if (in.topic == t_steer) steering.push_back(std::make_shared<const SteeringReport>(deserialize<SteeringReport>(*in.message)));
      else if (in.topic == t_route) route = std::make_shared<const LaneletRoute>(deserialize<LaneletRoute>(*in.message));
#ifdef LR_ML_PLANNER_ACCEL
      else if (in.topic == t_acc) acceleration_mps2 = deserialize<AccelWithCovarianceStamped>(*in.message).accel.accel.linear.x;
#endif
    }
    if (queue == "latest") {
      // keep last 1 (traffic signals: 10)
      const auto keep = [](auto & v, size_t n) {
        if (v.size() > n) v.erase(v.begin(), v.end() - static_cast<std::ptrdiff_t>(n));
      };
      keep(odometry, 1);
      keep(objects, 1);
      keep(turns, 1);
      keep(steering, 1);
      keep(signals, 10);
    }
    auto tracked = objects;
    if (remap_unsupported_objects) tracked = autoware::ml_planner::utils::remap_unsupported_objects_to_pedestrian(tracked);
    const auto buffer = core.update_buffer(odometry, tracked, signals, turns, steering, route);
    odometry.clear();
    objects.clear();
    signals.clear();
    turns.clear();
    steering.clear();
    route.reset();  // Newest: handed over once; the core keeps it
    const double t = static_cast<double>(tick - *origin) * 1e-9;
    std::string skip;
    std::optional<autoware::ml_planner::PlannerOutput> result;
    std::optional<double> repeat_diff;
    autoware_perception_msgs::msg::TrafficLightGroup our_light;
    rclcpp::Time frame_time;
    if (!buffer) {
      skip = "buffer: " + buffer.error();
    } else if (auto input = core.create_input_data(buffer.value()); !input) {
      skip = "input: " + input.error();
    } else {
      auto input_map = std::move(input.value());
      frame_time = core.frame_time();
      our_light = core.get_first_traffic_light_on_route();
      autoware::ml_planner::preprocess::normalize_input_data(input_map);
      if (!autoware::ml_planner::utils::check_input_map(input_map)) {
        skip = "input contains invalid values";
      } else if (const auto inference = core.run_inference(input_map); !inference) {
        skip = "inference: " + inference.error();
      } else {
        if (repeat) {
          // The model output itself (postprocessing keeps state, so it is not run twice).
          const auto again = core.run_inference(input_map);
          if (again && again->trajectory.size() == inference->trajectory.size()) {
            double worst = 0.0;
            for (size_t k = 0; k < again->trajectory.size(); ++k) {
              worst = std::max(worst, static_cast<double>(std::abs(again->trajectory[k] - inference->trajectory[k])));
            }
            repeat_diff = worst;
          } else {
            repeat_diff = -1.0;
          }
        }
#ifdef LR_ML_PLANNER_ACCEL
        result = core.create_planner_output(
          *inference, frame_time, generator_uuid, core.current_steering_angle(), acceleration_mps2);
#else
        result = core.create_planner_output(*inference, frame_time, generator_uuid, core.current_steering_angle());
#endif
      }
    }
    if (!skip.empty()) {
      ++skipped;
      const auto reason = skip.substr(0, 60);
      if (skip_reasons[reason]++ == 0) first_skips.emplace_back(t, skip);
      continue;
    }
    ++published;
    if (repeat_diff) repeat_xy.add(t, *repeat_diff);
    const Nanoseconds frame = frame_time.nanoseconds();
    ours_frames[frame] = true;
    const double frame_lag_ms = static_cast<double>(tick - frame) * 1e-6;
    const auto raw_it = psim_raw.find(frame);
    const auto out_it = psim_out.find(frame);
    const auto cand_it = psim_cand.find(frame);
    const bool is_matched = raw_it != psim_raw.end();
    if (is_matched) ++matched;
    double rxy = -1, oxy = -1, ov = -1, cxy = -1;
    bool rsize = false;
    if (is_matched && result->raw_trajectory) {
      const auto d = diff(*result->raw_trajectory, raw_it->second);
      rxy = d.max_xy;
      rsize = d.size_differs;
      raw_xy.add(t, rxy);
    }
    if (!result->trajectory) ++no_trajectory_ours;
    // The first traffic light on the route, as published in the same cycle (just before the trajectory).
    int light_same = -1;
    if (const auto log_it = psim_out_log.find(frame); log_it != psim_out_log.end()) {
      auto it = psim_tl_by_log.upper_bound(log_it->second);
      if (it != psim_tl_by_log.begin()) {
        --it;
        const auto & theirs = it->second;
        light_same = theirs.traffic_light_group_id == our_light.traffic_light_group_id &&
                     theirs.elements.size() == our_light.elements.size();
        for (size_t k = 0; light_same && k < theirs.elements.size(); ++k) {
          light_same = theirs.elements[k].color == our_light.elements[k].color &&
                       theirs.elements[k].shape == our_light.elements[k].shape &&
                       theirs.elements[k].status == our_light.elements[k].status;
        }
        ++lights_compared;
        if (!light_same) {
          ++lights_differ;
          if (lights_differ <= 5) {
            std::printf("  light differs at %.3f s: psim group %ld (%zu elements%s), ours %ld (%zu elements%s)\n", t,
              static_cast<long>(theirs.traffic_light_group_id), theirs.elements.size(),
              theirs.elements.empty() ? "" : (" color " + std::to_string(theirs.elements[0].color)).c_str(),
              static_cast<long>(our_light.traffic_light_group_id), our_light.elements.size(),
              our_light.elements.empty() ? "" : (" color " + std::to_string(our_light.elements[0].color)).c_str());
          }
        }
      }
    }
    // The agents the model was given, through its predicted objects (ids and current positions).
    double agents_xy = -1;
    int agents_same = -1;
    if (const auto pred_it = psim_pred.find(frame); pred_it != psim_pred.end()) {
      const auto & a = pred_it->second.objects;
      const auto & b = result->predicted_objects.objects;
      agents_same = a.size() == b.size();
      agents_xy = 0;
      for (size_t k = 0; agents_same && k < a.size(); ++k) {
        agents_same = a[k].object_id.uuid == b[k].object_id.uuid;
        const auto & p = a[k].kinematics.initial_pose_with_covariance.pose.position;
        const auto & q = b[k].kinematics.initial_pose_with_covariance.pose.position;
        agents_xy = std::max(agents_xy, std::hypot(p.x - q.x, p.y - q.y));
        if (!a[k].kinematics.predicted_paths.empty() && !b[k].kinematics.predicted_paths.empty()) {
          const auto & pa = a[k].kinematics.predicted_paths[0].path;
          const auto & pb = b[k].kinematics.predicted_paths[0].path;
          for (size_t j = 0; j < std::min(pa.size(), pb.size()); ++j) {
            agents_pred_xy_max = std::max(agents_pred_xy_max,
              std::hypot(pa[j].position.x - pb[j].position.x, pa[j].position.y - pb[j].position.y));
          }
        }
      }
      ++agents_compared;
      if (!agents_same) ++agents_differ;
      if (agents_same) agent_xy.add(t, agents_xy);
    }
    if (out_it != psim_out.end() && result->trajectory) {
      const auto d = diff(*result->trajectory, out_it->second);
      oxy = d.max_xy;
      ov = d.max_v;
      out_xy.add(t, oxy);
      out_v.add(t, ov);
    }
    const size_t n_ours = result->candidate_trajectories.candidate_trajectories.size();
    const size_t n_psim = cand_it == psim_cand.end() ? 0 : cand_it->second.candidate_trajectories.size();
    if (cand_it != psim_cand.end()) {
      if (n_ours != n_psim) ++cand_count_differs;
      for (size_t i = 0; i < std::min(n_ours, n_psim); ++i) {
        cxy = std::max(cxy, diff(as_trajectory(result->candidate_trajectories.candidate_trajectories[i]),
                                 as_trajectory(cand_it->second.candidate_trajectories[i])).max_xy);
      }
      if (cxy >= 0) cand_xy.add(t, cxy);
    }
    if (out.is_open()) {
      out << t << ',' << static_cast<double>(frame - *origin) * 1e-9 << ',' << is_matched << ',' << rxy << ',' << rsize
          << ',' << oxy << ',' << ov << ',' << n_psim << ',' << n_ours << ',' << cxy << ',' << frame_lag_ms << ','
          << light_same << ',' << agents_same << ',' << result->predicted_objects.objects.size() << '\n';
    }
  }
  int psim_unmatched = 0;
  for (const auto & [frame, _] : psim_raw) {
    if (!ours_frames.count(frame)) ++psim_unmatched;
  }
  std::printf(
    "ours: %d cycles published, %d skipped, %d without a trajectory (optimization failed); psim: %zu raw, %zu "
    "trajectories, %zu candidate messages\n",
    published, skipped, no_trajectory_ours, psim_raw.size(), psim_out.size(), psim_cand.size());
  for (const auto & [t, s] : first_skips) std::printf("  first skip of its kind at %.3f s: %s\n", t, s.c_str());
  std::printf(
    "matched by frame time: %d of our cycles; psim cycles with no cycle of ours at that frame time: %d; candidate "
    "count differs: %d\n",
    matched, psim_unmatched, cand_count_differs);
  std::printf("first traffic light on the route: %d of %d cycles differ\n", lights_differ, lights_compared);
  std::printf("agents (predicted objects' ids in order): %d of %d cycles differ; predicted paths max |diff| %.4g m\n",
    agents_differ, agents_compared, agents_pred_xy_max);
  agent_xy.print();
  raw_xy.print();
  out_xy.print();
  out_v.print();
  cand_xy.print();
  if (repeat) repeat_xy.print();
  rclcpp::shutdown();
  return 0;
}
