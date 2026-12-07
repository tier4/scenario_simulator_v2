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

#ifndef LANELET_MATCHING_ANALYSIS__EVALUATE_HPP_
#define LANELET_MATCHING_ANALYSIS__EVALUATE_HPP_

#include <lanelet2_core/primitives/Lanelet.h>

#include <cstdint>
#include <filesystem>
#include <geometry_msgs/msg/pose.hpp>
#include <lanelet_matching_analysis/config.hpp>

namespace lanelet_matching_analysis
{
/// @brief Everything observed about one (x, y, z, yaw) sample. Ids use 0 for "none".
struct SampleResult
{
  // ---- probe: raw stage-0 candidates from `findMatchingLanes` -------------------------------
  std::uint16_t bbox_cand_count = 0;
  lanelet::Id bbox_cand0_id = 0;
  float bbox_cand0_offset = 0.0f;
  lanelet::Id bbox_cand1_id = 0;
  float bbox_cand1_offset = 0.0f;

  // ---- lower layer ---------------------------------------------------------------------------
  bool lw_matched = false;
  lanelet::Id lw_lanelet_id = 0;
  double lw_s = 0.0;
  double lw_offset = 0.0;
  float lw_roll = 0.0f;
  float lw_pitch = 0.0f;
  float lw_lanelet_yaw = 0.0f;
  bool lw_rt_ok = false;
  double lw_rt_x = 0.0;
  double lw_rt_y = 0.0;
  double lw_rt_z = 0.0;
  float lw_rt_yaw = 0.0f;

  // ---- upper layer ---------------------------------------------------------------------------
  bool cz_matched = false;
  lanelet::Id cz_lanelet_id = 0;
  double cz_s = 0.0;
  double cz_offset = 0.0;
  float cz_roll = 0.0f;
  float cz_pitch = 0.0f;
  float cz_lanelet_yaw = 0.0f;
  double cz_rt_x = 0.0;
  double cz_rt_y = 0.0;
  double cz_rt_z = 0.0;
  float cz_rt_yaw = 0.0f;
  bool cz_has_alternative = false;

  std::uint8_t flags = 0;
};

/**
 * @brief Activate a map and parse it right away.
 *
 * `traffic_simulator::lanelet_map::activate` only records the path; the map is parsed, and the
 * per-lanelet caches the matching APIs read are built, on the first access that follows.
 *
 * @return Every lanelet id on the map.
 */
auto activateMap(const std::filesystem::path & map_path) -> lanelet::Ids;

/**
 * @brief Evaluate one pose against the lane-matching APIs.
 *
 * The authoritative values always come from the real entry points
 * (`lanelet_wrapper::pose::toLaneletPose` and
 * `traffic_simulator::pose::toCanonicalizedLaneletPose`)
 * - this function never reimplements the matching logic, so it keeps measuring the library rather
 * than a copy of it that would drift silently between revisions.
 *
 * The `findMatchingLanes` probe is purely additive: it records what the bounding-box stage saw,
 * from which the fallback stage can be attributed after the fact, without instrumenting
 * traffic_simulator.
 */
auto evaluate(
  const geometry_msgs::msg::Pose & map_pose, const EntityConfig & entity,
  const MatchingConfig & matching) -> SampleResult;

/// @brief Build a map pose from a grid sample. Roll and pitch are always zero: the grid sweeps
///        heading only, so the entity is level by construction.
auto makeMapPose(double x, double y, double z, double yaw) -> geometry_msgs::msg::Pose;
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__EVALUATE_HPP_
