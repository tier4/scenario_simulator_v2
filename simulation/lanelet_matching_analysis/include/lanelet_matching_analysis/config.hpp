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

#ifndef LANELET_MATCHING_ANALYSIS__CONFIG_HPP_
#define LANELET_MATCHING_ANALYSIS__CONFIG_HPP_

#include <cstdint>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <traffic_simulator/data_type/routing_graph_type.hpp>
#include <traffic_simulator_msgs/msg/bounding_box.hpp>
#include <vector>

namespace lanelet_matching_analysis
{
struct TierConfig
{
  std::string name;
  double pitch;
  /// @brief Maximum distance from a lanelet polygon; `std::nullopt` means "the rest of the map
  ///        bounding box", which is only valid for the last (coarsest) tier.
  std::optional<double> dilation;
};

/**
 * @brief Everything that determines *which points are sampled*.
 *
 * This is hashed separately from the rest of the configuration on purpose. Two dumps can only be
 * compared if they sampled the same points, and that must not depend on the bounding box, the
 * matching distance, or anything else about how the samples are evaluated.
 */
struct GridConfig
{
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<TierConfig> tiers;
  double map_bbox_margin = 10.0;
  std::vector<std::string> region_subtypes;
  std::string z_mode = "nearest_lanelet";
  double z_constant = 0.0;
  std::uint64_t max_points = 5000000;
  std::size_t yaw_count = 8;
  double yaw_offset_deg = 0.0;
};

/// @brief Runtime parameters of the matched entity. Swept over never, recorded always.
struct EntityConfig
{
  traffic_simulator_msgs::msg::BoundingBox bounding_box;
  bool include_crosswalk = false;
  double matching_distance = 2.55;
  traffic_simulator::RoutingGraphType routing_graph_type =
    traffic_simulator::RoutingGraphType::VEHICLE_WITH_ROAD_SHOULDER;
};

struct MatchingConfig
{
  bool layer_lower = true;
  bool layer_upper = true;
  bool probe_bbox_candidates = true;
  /**
   * @brief Pins the `use_custom_centerline` ROS parameter that `LaneletLoader` reads.
   *
   * Its upstream default is still `true` (legacy). Flipping it regenerates every centerline and
   * therefore moves every `s` and `offset` on the map, so leaving it implicit would make dumps
   * silently incomparable across machines.
   */
  bool use_custom_centerline = false;
};

struct Config
{
  GridConfig grid;
  EntityConfig entity;
  MatchingConfig matching;

  /// @note Canonical JSON of the *effective* values, not of the file text: reformatting the YAML
  ///       or reordering its keys must not change the hash, but changing a value must.
  nlohmann::json grid_json;
  nlohmann::json run_json;
  std::string grid_config_sha256;
  std::string run_config_sha256;
};

/// @brief Parse a grid configuration YAML file, apply defaults, and compute both hashes.
auto loadConfig(const std::filesystem::path & path) -> Config;

auto toString(traffic_simulator::RoutingGraphType type) -> std::string;

auto toRoutingGraphType(const std::string & name) -> traffic_simulator::RoutingGraphType;
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__CONFIG_HPP_
