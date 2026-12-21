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
#include <lanelet_matching_analysis/evaluate.hpp>
#include <lanelet_matching_analysis/schema.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_map.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>
#include <traffic_simulator/utils/lanelet_map.hpp>
#include <traffic_simulator/utils/pose.hpp>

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

auto evaluate(
  const geometry_msgs::msg::Pose & map_pose, const EntityConfig & entity,
  const MatchingConfig & matching) -> SampleResult
{
  SampleResult result;

  if (matching.layer_lower) {
    try {
      if (
        const auto lanelet_pose = traffic_simulator::lanelet_wrapper::pose::toLaneletPose(
          map_pose, entity.bounding_box, entity.include_crosswalk, entity.matching_distance,
          entity.routing_graph_type)) {
        result.lw_matched = true;
        result.lw_lanelet_id = lanelet_pose->lanelet_id;
        result.lw_s = lanelet_pose->s;
        result.lw_offset = lanelet_pose->offset;
      }
    } catch (...) {
      result.flags |= schema::kLowerThrew;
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
      }
    } catch (...) {
      result.flags |= schema::kUpperThrew;
    }
  }

  return result;
}
}  // namespace lanelet_matching_analysis
