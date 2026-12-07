// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <cmath>
#include <geometry/quaternion/quaternion_to_euler.hpp>
#include <lanelet_matching_analysis/evaluate.hpp>
#include <lanelet_matching_analysis/schema.hpp>
#include <set>
#include <traffic_simulator/lanelet_wrapper/lanelet_map.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>
#include <traffic_simulator/utils/lanelet_map.hpp>
#include <traffic_simulator/utils/pose.hpp>
#include <utility>

namespace lanelet_matching_analysis
{
auto activateMap(const std::filesystem::path & map_path) -> lanelet::Ids
{
  traffic_simulator::lanelet_map::activate(map_path.string());
  return traffic_simulator::lanelet_wrapper::lanelet_map::laneletIds();
}

auto makeMapPose(const double x, const double y, const double z, const double yaw)
  -> geometry_msgs::msg::Pose
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = std::sin(yaw * 0.5);
  pose.orientation.w = std::cos(yaw * 0.5);
  return pose;
}

namespace
{
auto yawOf(const geometry_msgs::msg::Quaternion & orientation) -> double
{
  return math::geometry::convertQuaternionToEulerAngle(orientation).z;
}
}  // namespace

auto evaluate(
  const geometry_msgs::msg::Pose & map_pose, const EntityConfig & entity,
  const MatchingConfig & matching) -> SampleResult
{
  namespace lanelet_wrapper_pose = traffic_simulator::lanelet_wrapper::pose;

  SampleResult result;

  if (matching.probe_bbox_candidates) {
    try {
      if (
        const auto candidates = lanelet_wrapper_pose::findMatchingLanes(
          map_pose, entity.bounding_box, entity.include_crosswalk, entity.matching_distance,
          lanelet_wrapper_pose::DEFAULT_MATCH_TO_LANE_REDUCTION_RATIO, entity.routing_graph_type)) {
        result.bbox_cand_count = static_cast<std::uint16_t>(candidates->size());
        /*
          `findMatchingLanes` returns a set ordered by *signed* offset, while `matchToLane` picks
          the smallest offset in absolute value. Re-sorting here reproduces that tie-break so
          that `bbox_cand0_id` is the id the bounding-box stage actually settled on. This is
          derived data only: it never feeds the authoritative columns below.
        */
        std::set<std::pair<double, lanelet::Id>> by_absolute_offset;
        for (const auto & [offset, lanelet_id] : *candidates) {
          by_absolute_offset.emplace(std::abs(offset), lanelet_id);
        }
        const auto signedOffsetOf = [&candidates](const lanelet::Id lanelet_id) {
          for (const auto & [offset, candidate_id] : *candidates) {
            if (candidate_id == lanelet_id) {
              return offset;
            }
          }
          return 0.0;
        };
        auto candidate = by_absolute_offset.begin();
        result.bbox_cand0_id = candidate->second;
        result.bbox_cand0_offset = static_cast<float>(signedOffsetOf(candidate->second));
        if (++candidate != by_absolute_offset.end()) {
          result.bbox_cand1_id = candidate->second;
          result.bbox_cand1_offset = static_cast<float>(signedOffsetOf(candidate->second));
        }
      }
    } catch (...) {
      result.flags |= schema::kProbeThrew;
    }
  }

  if (matching.layer_lower) {
    std::optional<traffic_simulator::LaneletPose> lanelet_pose;
    try {
      lanelet_pose = lanelet_wrapper_pose::toLaneletPose(
        map_pose, entity.bounding_box, entity.include_crosswalk, entity.matching_distance,
        entity.routing_graph_type);
    } catch (...) {
      result.flags |= schema::kLowerThrew;
    }

    if (lanelet_pose) {
      result.lw_matched = true;
      result.lw_lanelet_id = lanelet_pose->lanelet_id;
      result.lw_s = lanelet_pose->s;
      result.lw_offset = lanelet_pose->offset;
      result.lw_roll = static_cast<float>(lanelet_pose->rpy.x);
      result.lw_pitch = static_cast<float>(lanelet_pose->rpy.y);
      result.lw_lanelet_yaw = static_cast<float>(lanelet_pose->rpy.z);

      /*
        The round trip is the baseline-free quality signal: |round trip - input| is meaningful on
        its own, and it stays comparable across revisions even when the matched lanelet id
        changes. `toMapPose` throws rather than returning nullopt, hence the catch.
      */
      try {
        const auto round_trip = lanelet_wrapper_pose::toMapPose(*lanelet_pose, true);
        result.lw_rt_ok = true;
        result.lw_rt_x = round_trip.pose.position.x;
        result.lw_rt_y = round_trip.pose.position.y;
        result.lw_rt_z = round_trip.pose.position.z;
        result.lw_rt_yaw = static_cast<float>(yawOf(round_trip.pose.orientation));
      } catch (...) {
        result.flags |= schema::kRoundTripThrew;
      }
    }
  }

  if (matching.layer_upper) {
    try {
      if (
        const auto canonicalized = traffic_simulator::pose::toCanonicalizedLaneletPose(
          map_pose, entity.bounding_box, entity.include_crosswalk, entity.matching_distance)) {
        const auto lanelet_pose = static_cast<traffic_simulator::LaneletPose>(*canonicalized);
        result.cz_matched = true;
        result.cz_lanelet_id = lanelet_pose.lanelet_id;
        result.cz_s = lanelet_pose.s;
        result.cz_offset = lanelet_pose.offset;
        result.cz_roll = static_cast<float>(lanelet_pose.rpy.x);
        result.cz_pitch = static_cast<float>(lanelet_pose.rpy.y);
        result.cz_lanelet_yaw = static_cast<float>(lanelet_pose.rpy.z);
        result.cz_has_alternative = canonicalized->hasAlternativeLaneletPose();

        /// @note The upper layer already computed and cached its map pose, so reading the round
        ///       trip back out costs nothing.
        const auto round_trip = static_cast<geometry_msgs::msg::Pose>(*canonicalized);
        result.cz_rt_x = round_trip.position.x;
        result.cz_rt_y = round_trip.position.y;
        result.cz_rt_z = round_trip.position.z;
        result.cz_rt_yaw = static_cast<float>(yawOf(round_trip.orientation));
      }
    } catch (...) {
      result.flags |= schema::kUpperThrew;
    }
  }

  return result;
}
}  // namespace lanelet_matching_analysis
