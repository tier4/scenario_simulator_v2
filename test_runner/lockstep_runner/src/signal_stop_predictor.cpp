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

// Copied from universe (the version psim's underlay builds):
// - perception/autoware_map_based_prediction/lib/priority_predictor/traffic_signal_stop_predictor.cpp
//   (TrafficSignalStopPredictor, addTrafficSignalStopHypotheses, can_stop_before_stop_line,
//   buildLaneletPathFromPredictedPath, clipPathAtStopLine, stopLineChord, collectRoadLanelets)
// - core/common/autoware_lanelet2_utils/src/nn_search.cpp (LaneletRTree)
// The functions the library exports are called, not copied. See signal_stop_predictor.hpp for what
// differs (only how the closest lanelet is searched, with the same result).

#include "lockstep_runner/signal_stop_predictor.hpp"

#include <autoware/lanelet2_utils/geometry.hpp>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <autoware/lanelet2_utils/nn_search.hpp>
#include <autoware/object_recognition_utils/object_recognition_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <boost/function_output_iterator.hpp>
#include <boost/geometry.hpp>

#include <lanelet2_core/Attribute.h>
#include <lanelet2_routing/LaneletPath.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace lockstep_runner
{
namespace mbp = autoware::map_based_prediction;
namespace pp = autoware::map_based_prediction::priority_predictor;

namespace
{
bool isRoadLanelet(const lanelet::ConstLanelet & lanelet)
{
  if (!lanelet.hasAttribute(lanelet::AttributeName::Subtype)) {
    return true;
  }
  const auto subtype = lanelet.attribute(lanelet::AttributeName::Subtype).value();
  return subtype != lanelet::AttributeValueString::Crosswalk &&
         subtype != lanelet::AttributeValueString::Walkway;
}

lanelet::ConstLanelets collectRoadLanelets(const lanelet::LaneletMap & lanelet_map)
{
  lanelet::ConstLanelets road_lanelets;
  for (const auto & lanelet : lanelet_map.laneletLayer) {
    if (isRoadLanelet(lanelet)) {
      road_lanelets.push_back(lanelet);
    }
  }
  return road_lanelets;
}

std::pair<geometry_msgs::msg::Point, geometry_msgs::msg::Point> stopLineChord(
  const lanelet::ConstLineString3d & stop_line)
{
  geometry_msgs::msg::Point c1;
  c1.x = stop_line.front().x();
  c1.y = stop_line.front().y();
  c1.z = stop_line.front().z();
  geometry_msgs::msg::Point c2;
  c2.x = stop_line.back().x();
  c2.y = stop_line.back().y();
  c2.z = stop_line.back().z();
  return {c1, c2};
}

void clipPathAtStopLine(mbp::PredictedPath & path, const lanelet::ConstLineString3d & stop_line)
{
  if (path.path.size() < 2 || stop_line.size() < 2) {
    return;
  }
  const auto [c1, c2] = stopLineChord(stop_line);
  for (size_t i = 1; i < path.path.size(); ++i) {
    const auto crossing_point =
      autoware_utils::intersect(path.path.at(i - 1).position, path.path.at(i).position, c1, c2);
    if (crossing_point) {
      auto crossing = path.path.at(i);
      crossing.position = *crossing_point;
      path.path.resize(i);
      path.path.push_back(crossing);
      return;
    }
  }
}

bool can_stop_before_stop_line(
  const mbp::TrackedObject & object, const mbp::PosePath & predicted_path,
  const lanelet::ConstLineString3d & stop_line, const mbp::path_cut::MaxDecelerationParams & max_decel_params)
{
  const auto distance_to_line = pp::arcLengthToStopLine(predicted_path, stop_line);
  if (!distance_to_line) {
    return false;
  }
  const auto & twist = object.kinematics.twist_with_covariance.twist;
  const double object_speed = std::hypot(twist.linear.x, twist.linear.y);
  const double max_deceleration = mbp::path_cut::max_deceleration_for_label(
    max_decel_params, autoware::object_recognition_utils::getHighestProbLabel(object.classification));
  return mbp::path_cut::can_stop_before_the_line(*distance_to_line, object_speed, max_deceleration);
}

std::uint64_t bits(double value)
{
  std::uint64_t b = 0;
  std::memcpy(&b, &value, sizeof b);
  return b;
}
}  // namespace

// --- ClosestLaneletSearch (LaneletRTree) ---

ClosestLaneletSearch::ClosestLaneletSearch(const lanelet::ConstLanelets & lanelets) : lanelets_(lanelets)
{
  std::vector<Node> nodes;
  nodes.reserve(lanelets_.size());
  polygons_.reserve(lanelets_.size());
  for (size_t i = 0; i < lanelets_.size(); ++i) {
    polygons_.push_back(lanelets_[i].polygon2d().basicPolygon());
    nodes.emplace_back(boost::geometry::return_envelope<autoware_utils_geometry::Box2d>(polygons_.back()), i);
  }
  rtree_ = Rtree(nodes);
}

ClosestLaneletSearch::~ClosestLaneletSearch()
{
  if (std::getenv("LOCKSTEP_PREDICTION_STATS")) {
    std::fprintf(
      stderr, "closest lanelet search: %zu queries, %zu cache hits, %zu needed the nearest query\n", queries_,
      cache_hits_, exact_searches_);
  }
}

size_t ClosestLaneletSearch::KeyHash::operator()(const Key & key) const
{
  std::uint64_t hash = 1469598103934665603ULL;
  for (const auto word : key) {
    hash = (hash ^ word) * 1099511628211ULL;
  }
  return static_cast<size_t>(hash);
}

std::optional<lanelet::ConstLanelet> ClosestLaneletSearch::get_closest_lanelet(const geometry_msgs::msg::Pose & search_pose)
{
  ++queries_;
  const Key key{bits(search_pose.position.x),    bits(search_pose.position.y),    bits(search_pose.position.z),
                bits(search_pose.orientation.x), bits(search_pose.orientation.y), bits(search_pose.orientation.z),
                bits(search_pose.orientation.w)};
  if (const auto it = cache_.find(key); it != cache_.end()) {
    ++cache_hits_;
    return it->second;
  }
  if (cache_.size() > 1'000'000) cache_.clear();  // bounded memory; a miss only costs a search
  auto fast = search_by_boxes(search_pose);
  auto result = fast ? std::move(*fast) : (++exact_searches_, search(search_pose));
  cache_.emplace(key, result);
  return result;
}

// LaneletRTree::get_closest_lanelet without its nearest query (about 1 ms per call on these maps: it
// walks every node whose box holds the point before it returns the first value). Its result depends on
// the order the query visits the lanelets in only through near ties; this finds the same lanelet with
// box queries and returns nullopt (search() then runs) whenever the order could matter:
// - With d the smallest polygon distance over all lanelets: the nearest query visits every lanelet
//   whose box is within d before it stops, and pushes every lanelet at distance d (dist <= min_dist
//   always holds for them). lanelet2_utils::get_closest_lanelet then keeps, of what was pushed, the
//   lanelets whose comparable distance is within epsilon (2.2e-16 m^2) of the smallest: exactly the
//   lanelets at the smallest comparable distance, provided no lanelet is within 1e-9 m^2 above it
//   (those could be kept or not depending on the order).
// - d is found by growing a square around the point until the closest polygon in it is nearer than the
//   square's half width (every lanelet outside is then farther).
// - Among the kept lanelets, the angle comparison keeps the first of equal angles: the result is taken
//   only when get_closest_lanelet gives the same lanelet with them in one order and in the reverse.
std::optional<std::optional<lanelet::ConstLanelet>> ClosestLaneletSearch::search_by_boxes(
  const geometry_msgs::msg::Pose & search_pose) const
{
  if (lanelets_.empty()) {
    return std::nullopt;
  }
  const auto search_point = lanelet::BasicPoint2d(search_pose.position.x, search_pose.position.y);
  constexpr double separation = 1e-6;  // [m] between the closest polygon and the square's edge
  std::vector<size_t> near;
  double min_dist = std::numeric_limits<double>::max();
  for (double half = 1.0;; half *= 4.0) {
    if (half > 1e5) {
      return std::nullopt;
    }
    const autoware_utils_geometry::Box2d around(
      autoware_utils_geometry::Point2d(search_point.x() - half, search_point.y() - half),
      autoware_utils_geometry::Point2d(search_point.x() + half, search_point.y() + half));
    near.clear();
    rtree_.query(
      boost::geometry::index::intersects(around),
      boost::make_function_output_iterator([&near](const Node & node) { near.push_back(node.second); }));
    min_dist = std::numeric_limits<double>::max();
    for (const auto i : near) {
      min_dist = std::min(min_dist, boost::geometry::distance(search_point, polygons_[i]));
    }
    if (!near.empty() && min_dist + separation < half) {
      break;
    }
  }
  double min_comparable = std::numeric_limits<double>::max();
  std::vector<double> comparable(near.size());
  for (size_t k = 0; k < near.size(); ++k) {
    comparable[k] = boost::geometry::comparable_distance(polygons_[near[k]], search_point);
    min_comparable = std::min(min_comparable, comparable[k]);
  }
  lanelet::ConstLanelets closest;
  for (size_t k = 0; k < near.size(); ++k) {
    const bool at_min_dist = boost::geometry::distance(search_point, polygons_[near[k]]) == min_dist;
    const bool at_min_comparable = comparable[k] == min_comparable;
    if (at_min_dist != at_min_comparable) {
      return std::nullopt;  // the two distances disagree on which is closest
    }
    if (at_min_comparable) {
      closest.push_back(lanelets_[near[k]]);
    } else if (comparable[k] <= min_comparable + 1e-9) {
      return std::nullopt;  // a near tie: the order matters
    }
  }
  if (closest.size() == 1) {
    return std::optional<lanelet::ConstLanelet>(closest.front());
  }
  const auto forward = autoware::experimental::lanelet2_utils::get_closest_lanelet(closest, search_pose);
  const lanelet::ConstLanelets reversed(closest.rbegin(), closest.rend());
  const auto backward = autoware::experimental::lanelet2_utils::get_closest_lanelet(reversed, search_pose);
  if (!forward || !backward || forward->id() != backward->id()) {
    return std::nullopt;  // equal angles: the first in LaneletRTree's order wins
  }
  return std::optional<lanelet::ConstLanelet>(forward);
}

std::optional<lanelet::ConstLanelet> ClosestLaneletSearch::search(const geometry_msgs::msg::Pose & search_pose) const
{
  if (lanelets_.empty()) {
    return std::nullopt;
  }
  const auto search_point = lanelet::BasicPoint2d(search_pose.position.x, search_pose.position.y);
  const auto query_nearest = boost::geometry::index::nearest(search_point, lanelets_.size());

  auto min_dist = std::numeric_limits<double>::max();
  lanelet::ConstLanelets candidates;
  for (auto query_it = rtree_.qbegin(query_nearest); query_it != rtree_.qend(); ++query_it) {
    const auto approx_dist_to_lanelet = boost::geometry::distance(search_point, query_it->first);
    if (approx_dist_to_lanelet > min_dist) {
      break;
    }
    const auto dist = boost::geometry::distance(search_point, polygons_[query_it->second]);
    if (dist <= min_dist) {
      candidates.push_back(lanelets_.at(query_it->second));
      min_dist = dist;
    }
  }
  return autoware::experimental::lanelet2_utils::get_closest_lanelet(candidates, search_pose);
}

// --- SignalStopPredictor (TrafficSignalStopPredictor) ---

void SignalStopPredictor::setLaneletMap(std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr)
{
  lanelet_map_ptr_ = std::move(lanelet_map_ptr);
  if (!lanelet_map_ptr_) {
    road_lanelet_search_.reset();
    return;
  }
  road_lanelet_search_.emplace(collectRoadLanelets(*lanelet_map_ptr_));
}

void SignalStopPredictor::setTrafficSignal(
  const autoware_perception_msgs::msg::TrafficLightGroupArray & traffic_signals, const rclcpp::Time & now)
{
  traffic_signal_id_map_.clear();
  for (const auto & group : traffic_signals.traffic_light_groups) {
    traffic_signal_id_map_[group.traffic_light_group_id] = group;
  }
  stabilized_traffic_signal_id_map_ = pp::stabilizeTrafficSignalMap(
    traffic_signal_id_map_, signal_stabilize_state_, now, params_.stop_time_hysteresis, params_.go_time_hysteresis,
    params_.signal_retention_timeout);
  latest_traffic_signal_time_ = now;
}

std::vector<SignalStopPredictor::PredictedPath> SignalStopPredictor::addStopHypotheses(
  const pp::ObjectPrediction & prediction, const rclcpp::Time & now)
{
  if (!road_lanelet_search_) {
    return prediction.predicted_paths;
  }
  const bool signal_observation_stale =
    signal_observation_timeout_ > 0.0 &&
    (!latest_traffic_signal_time_ || (now - *latest_traffic_signal_time_).seconds() > signal_observation_timeout_);
  if (signal_observation_stale) {
    signal_stabilize_state_.clear();
    stabilized_traffic_signal_id_map_.clear();
    return prediction.predicted_paths;
  }
  return addTrafficSignalStopHypotheses(prediction);
}

std::vector<SignalStopPredictor::PredictedPath> SignalStopPredictor::addTrafficSignalStopHypotheses(
  const pp::ObjectPrediction & prediction)
{
  const mbp::TrackedObject & object = prediction.object;
  const std::vector<PredictedPath> & predicted_paths = prediction.predicted_paths;
  if (predicted_paths.empty()) {
    return predicted_paths;
  }
  std::vector<PredictedPath> result = predicted_paths;

  for (size_t i = 0; i < predicted_paths.size(); ++i) {
    PredictedPath predicted_path = predicted_paths.at(i);
    if (predicted_path.path.size() < 2) {
      continue;
    }

    // findTrafficLightLaneletOnPredictedPath -> buildLaneletPathFromPredictedPath (3 m samples)
    constexpr double sample_interval_m = 3.0;
    lanelet::ConstLanelets lanelets;
    std::optional<lanelet::Id> prev_id;
    const auto add_lanelet_at = [&](const geometry_msgs::msg::Pose & pose) {
      const auto lanelet_opt = road_lanelet_search_->get_closest_lanelet(pose);
      if (!lanelet_opt) {
        return;
      }
      if (prev_id && *prev_id == lanelet_opt->id()) {
        return;
      }
      prev_id = lanelet_opt->id();
      lanelets.push_back(*lanelet_opt);
    };
    add_lanelet_at(predicted_path.path.front());
    double dist = 0.0;
    double next_sample = sample_interval_m;
    for (size_t j = 1; j < predicted_path.path.size(); ++j) {
      dist += autoware_utils::calc_distance2d(predicted_path.path.at(j - 1), predicted_path.path.at(j));
      if (dist >= next_sample) {
        add_lanelet_at(predicted_path.path.at(j));
        next_sample += sample_interval_m;
      }
    }
    if (predicted_path.path.size() > 1) {
      add_lanelet_at(predicted_path.path.back());
    }
    lanelet::ConstLanelet target_lanelet_signal_object;
    if (!pp::findTrafficLightLaneletOnPath(lanelet::routing::LaneletPath(lanelets), target_lanelet_signal_object)) {
      continue;
    }

    const std::optional<TrafficLightGroup> signal_status =
      pp::getSignalForLanelet(stabilized_traffic_signal_id_map_, target_lanelet_signal_object);
    const std::optional<lanelet::ConstLineString3d> related_stop_line =
      pp::getStopLineOrEntryEdge(target_lanelet_signal_object);
    const bool signal_requires_stop = pp::evaluateSignalStopRequirement(target_lanelet_signal_object, signal_status);
    const bool stop_line_ahead =
      related_stop_line &&
      pp::hasStopLineAhead(object.kinematics.pose_with_covariance.pose.position, predicted_path.path, *related_stop_line);
    if (!pp::shouldAddStopHypothesis(signal_requires_stop, stop_line_ahead)) {
      continue;
    }
    // Keep the constant-velocity path when the object cannot brake in time (it runs the light).
    if (!can_stop_before_stop_line(object, predicted_path.path, *related_stop_line, max_decel_params_)) {
      continue;
    }
    clipPathAtStopLine(predicted_path, *related_stop_line);
    if (predicted_path.path.size() < 2) {
      continue;
    }
    result.at(i) = predicted_path;
  }
  return result;
}

}  // namespace lockstep_runner
