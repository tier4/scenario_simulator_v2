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

#ifndef LOCKSTEP_RUNNER__SIGNAL_STOP_PREDICTOR_HPP_
#define LOCKSTEP_RUNNER__SIGNAL_STOP_PREDICTOR_HPP_

// map_based_prediction's priority predictor (TrafficSignalStopPredictor, universe
// lib/priority_predictor/traffic_signal_stop_predictor.cpp), copied so that its lanelet search runs
// faster with the same results. In a window with many vehicles the node spends seconds per call in
// buildLaneletPathFromPredictedPath: LaneletRTree::get_closest_lanelet every 3 m of every predicted
// path, which rebuilds each candidate lanelet's polygon for every query.
//
// What changes, and why the output does not:
// - The R-tree is built as LaneletRTree builds it (same nodes, same rstar<16>, same order), so its
//   nearest query visits the lanelets in the same order, ties included.
// - The polygons (lanelet.polygon2d().basicPolygon()) are made once per road lanelet instead of on
//   every query; the distance is computed by the same boost function on the same points.
// - The closest lanelets are found with box queries instead of the nearest query (which walks every
//   node whose box holds the point), and the answer is taken only when it cannot depend on the order
//   the nearest query would visit them in; otherwise the nearest query runs (search_by_boxes).
// - The closest lanelet of a pose is remembered by the pose's exact bits (the search depends on the
//   pose only: the tree and the map do not change after setLaneletMap).
// - Everything else is the node's code, or calls the functions the library exports.

#include <autoware/map_based_prediction/data_structure.hpp>
#include <autoware/map_based_prediction/path_cut/path_cut_utils.hpp>
#include <autoware/map_based_prediction/priority_predictor/signal_stop_hysteresis.hpp>
#include <autoware/map_based_prediction/priority_predictor/traffic_signal_stop_predictor.hpp>
#include <autoware_utils_geometry/boost_geometry.hpp>
#include <rclcpp/time.hpp>

#include <autoware_perception_msgs/msg/predicted_path.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <boost/geometry/index/rtree.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

namespace lockstep_runner
{

// LaneletRTree::get_closest_lanelet with the polygons made once, and a cache by pose.
class ClosestLaneletSearch
{
public:
  explicit ClosestLaneletSearch(const lanelet::ConstLanelets & lanelets);
  ~ClosestLaneletSearch();  // prints the counts to stderr when LOCKSTEP_PREDICTION_STATS is set
  ClosestLaneletSearch(ClosestLaneletSearch &&) = default;
  std::optional<lanelet::ConstLanelet> get_closest_lanelet(const geometry_msgs::msg::Pose & search_pose);
  size_t queries() const { return queries_; }
  size_t cache_hits() const { return cache_hits_; }
  size_t exact_searches() const { return exact_searches_; }  // the misses that needed the nearest query

private:
  using Node = std::pair<autoware_utils_geometry::Box2d, size_t>;
  using Rtree = boost::geometry::index::rtree<Node, boost::geometry::index::rstar<16>>;
  using Key = std::array<std::uint64_t, 7>;  // the pose's position and orientation, bit for bit
  struct KeyHash
  {
    size_t operator()(const Key & key) const;
  };

  std::optional<lanelet::ConstLanelet> search(const geometry_msgs::msg::Pose & search_pose) const;
  // The same result with box queries instead of the nearest query, when the order of the nearest
  // query cannot matter; nullopt otherwise.
  std::optional<std::optional<lanelet::ConstLanelet>> search_by_boxes(const geometry_msgs::msg::Pose & search_pose) const;

  lanelet::ConstLanelets lanelets_;
  std::vector<lanelet::BasicPolygon2d> polygons_;  // lanelets_[i].polygon2d().basicPolygon()
  Rtree rtree_;
  std::unordered_map<Key, std::optional<lanelet::ConstLanelet>, KeyHash> cache_;
  size_t queries_ = 0, cache_hits_ = 0, exact_searches_ = 0;
};

class SignalStopPredictor
{
public:
  using PredictedPath = autoware_perception_msgs::msg::PredictedPath;
  using TrafficLightGroup = autoware_perception_msgs::msg::TrafficLightGroup;

  void setParameters(
    const autoware::map_based_prediction::priority_predictor::PriorityPredictionParams & params,
    double signal_observation_timeout)
  {
    params_ = params;
    signal_observation_timeout_ = signal_observation_timeout;
  }
  void set_max_deceleration(const autoware::map_based_prediction::path_cut::MaxDecelerationParams & params)
  {
    max_decel_params_ = params;
  }
  void setLaneletMap(std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr);
  void setTrafficSignal(
    const autoware_perception_msgs::msg::TrafficLightGroupArray & traffic_signals, const rclcpp::Time & now);
  std::vector<PredictedPath> addStopHypotheses(
    const autoware::map_based_prediction::priority_predictor::ObjectPrediction & prediction,
    const rclcpp::Time & now);
  const ClosestLaneletSearch * search() const { return road_lanelet_search_ ? &*road_lanelet_search_ : nullptr; }

private:
  std::vector<PredictedPath> addTrafficSignalStopHypotheses(
    const autoware::map_based_prediction::priority_predictor::ObjectPrediction & prediction);

  std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr_;
  std::optional<ClosestLaneletSearch> road_lanelet_search_;
  std::unordered_map<lanelet::Id, TrafficLightGroup> traffic_signal_id_map_;
  std::unordered_map<lanelet::Id, TrafficLightGroup> stabilized_traffic_signal_id_map_;
  std::unordered_map<lanelet::Id, autoware::map_based_prediction::priority_predictor::SignalStabilizeState>
    signal_stabilize_state_;
  std::optional<rclcpp::Time> latest_traffic_signal_time_;
  autoware::map_based_prediction::priority_predictor::PriorityPredictionParams params_;
  autoware::map_based_prediction::path_cut::MaxDecelerationParams max_decel_params_;
  double signal_observation_timeout_{0.0};
};

}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__SIGNAL_STOP_PREDICTOR_HPP_
