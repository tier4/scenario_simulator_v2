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

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <lanelet_matching_analysis/binary_format.hpp>
#include <lanelet_matching_analysis/config.hpp>
#include <limits>
#include <stdexcept>

namespace lanelet_matching_analysis
{
auto toString(const traffic_simulator::RoutingGraphType type) -> std::string
{
  switch (type) {
    case traffic_simulator::RoutingGraphType::VEHICLE:
      return "VEHICLE";
    case traffic_simulator::RoutingGraphType::PEDESTRIAN:
      return "PEDESTRIAN";
    case traffic_simulator::RoutingGraphType::VEHICLE_WITH_ROAD_SHOULDER:
      return "VEHICLE_WITH_ROAD_SHOULDER";
  }
  throw std::invalid_argument("unknown routing graph type");
}

auto toRoutingGraphType(const std::string & name) -> traffic_simulator::RoutingGraphType
{
  if (name == "VEHICLE") {
    return traffic_simulator::RoutingGraphType::VEHICLE;
  } else if (name == "PEDESTRIAN") {
    return traffic_simulator::RoutingGraphType::PEDESTRIAN;
  } else if (name == "VEHICLE_WITH_ROAD_SHOULDER") {
    return traffic_simulator::RoutingGraphType::VEHICLE_WITH_ROAD_SHOULDER;
  }
  throw std::invalid_argument("unknown routing graph type: " + name);
}

namespace
{
template <typename T>
auto valueOr(const YAML::Node & node, const std::string & key, T fallback) -> T
{
  return node and node[key] ? node[key].as<T>() : fallback;
}

auto validate(const GridConfig & grid) -> void
{
  if (grid.tiers.empty()) {
    throw std::invalid_argument("grid.tiers must not be empty");
  }
  if (grid.tiers.back().dilation.has_value()) {
    throw std::invalid_argument("the coarsest tier must have a null dilation (the map bbox)");
  }
  for (std::size_t i = 0; i + 1 < grid.tiers.size(); ++i) {
    if (not grid.tiers[i].dilation.has_value()) {
      throw std::invalid_argument("only the coarsest tier may have a null dilation");
    }
    /*
      Nesting is what makes the tiers a partition rather than an overlapping mess: regions must
      grow and pitches must coarsen, and each coarser pitch must be an exact multiple of the
      finer one so its lattice is a subset. Without the multiple, a coarse point could land
      inside a fine region and be sampled twice at different pitches.
    */
    const auto next_dilation =
      grid.tiers[i + 1].dilation.value_or(std::numeric_limits<double>::infinity());
    if (*grid.tiers[i].dilation >= next_dilation) {
      throw std::invalid_argument("grid.tiers dilations must be strictly increasing");
    }
    if (grid.tiers[i].pitch >= grid.tiers[i + 1].pitch) {
      throw std::invalid_argument("grid.tiers pitches must be strictly increasing");
    }
    const auto ratio = grid.tiers[i + 1].pitch / grid.tiers[i].pitch;
    if (std::abs(ratio - std::round(ratio)) > 1e-9) {
      throw std::invalid_argument(
        "each grid tier pitch must be an exact integer multiple of the previous one");
    }
  }
  if (grid.yaw_count == 0) {
    throw std::invalid_argument("yaw.count must be positive");
  }
  if (grid.z_mode != "nearest_lanelet" and grid.z_mode != "constant") {
    throw std::invalid_argument("grid.z.mode must be 'nearest_lanelet' or 'constant'");
  }
}

auto toJson(const GridConfig & grid) -> nlohmann::json
{
  auto tiers = nlohmann::json::array();
  for (const auto & tier : grid.tiers) {
    tiers.push_back(
      {{"name", tier.name},
       {"pitch", tier.pitch},
       {"dilation", tier.dilation ? nlohmann::json(*tier.dilation) : nlohmann::json(nullptr)}});
  }
  return nlohmann::json{
    {"origin", {{"x", grid.origin_x}, {"y", grid.origin_y}}},
    {"tiers", tiers},
    {"map_bbox_margin", grid.map_bbox_margin},
    {"region_subtypes", grid.region_subtypes},
    {"z", {{"mode", grid.z_mode}, {"constant", grid.z_constant}}},
    {"max_points", grid.max_points},
    {"yaw", {{"count", grid.yaw_count}, {"offset_deg", grid.yaw_offset_deg}}},
  };
}

auto toJson(const EntityConfig & entity, const MatchingConfig & matching) -> nlohmann::json
{
  return nlohmann::json{
    {"entity",
     {{"bounding_box",
       {{"center",
         {{"x", entity.bounding_box.center.x},
          {"y", entity.bounding_box.center.y},
          {"z", entity.bounding_box.center.z}}},
        {"dimensions",
         {{"x", entity.bounding_box.dimensions.x},
          {"y", entity.bounding_box.dimensions.y},
          {"z", entity.bounding_box.dimensions.z}}}}},
      {"include_crosswalk", entity.include_crosswalk},
      {"matching_distance", entity.matching_distance},
      {"routing_graph_type", toString(entity.routing_graph_type)}}},
    {"matching",
     {{"layer_lower", matching.layer_lower},
      {"layer_upper", matching.layer_upper},
      {"probe_bbox_candidates", matching.probe_bbox_candidates},
      {"use_custom_centerline", matching.use_custom_centerline}}},
  };
}
}  // namespace

auto loadConfig(const std::filesystem::path & path) -> Config
{
  const auto root = YAML::LoadFile(path.string());

  Config config;

  const auto grid_node = root["grid"];
  if (not grid_node) {
    throw std::invalid_argument("configuration has no 'grid' section: " + path.string());
  }

  if (const auto origin = grid_node["origin"]) {
    config.grid.origin_x = valueOr<double>(origin, "x", 0.0);
    config.grid.origin_y = valueOr<double>(origin, "y", 0.0);
  }

  for (const auto & tier_node : grid_node["tiers"]) {
    TierConfig tier;
    tier.name = tier_node["name"].as<std::string>();
    tier.pitch = tier_node["pitch"].as<double>();
    if (tier_node["dilation"] and not tier_node["dilation"].IsNull()) {
      tier.dilation = tier_node["dilation"].as<double>();
    }
    config.grid.tiers.push_back(tier);
  }

  config.grid.map_bbox_margin = valueOr<double>(grid_node, "map_bbox_margin", 10.0);
  config.grid.max_points = valueOr<std::uint64_t>(grid_node, "max_points", 5000000);

  if (const auto subtypes = grid_node["region_subtypes"]) {
    for (const auto & subtype : subtypes) {
      config.grid.region_subtypes.push_back(subtype.as<std::string>());
    }
  }

  if (const auto z_node = grid_node["z"]) {
    config.grid.z_mode = valueOr<std::string>(z_node, "mode", "nearest_lanelet");
    config.grid.z_constant = valueOr<double>(z_node, "constant", 0.0);
  }

  if (const auto yaw_node = root["yaw"]) {
    config.grid.yaw_count = valueOr<std::size_t>(yaw_node, "count", 8);
    config.grid.yaw_offset_deg = valueOr<double>(yaw_node, "offset_deg", 0.0);
  }

  if (const auto entity_node = root["entity"]) {
    if (const auto bounding_box = entity_node["bounding_box"]) {
      if (const auto center = bounding_box["center"]) {
        config.entity.bounding_box.center.x = valueOr<double>(center, "x", 0.0);
        config.entity.bounding_box.center.y = valueOr<double>(center, "y", 0.0);
        config.entity.bounding_box.center.z = valueOr<double>(center, "z", 0.0);
      }
      if (const auto dimensions = bounding_box["dimensions"]) {
        config.entity.bounding_box.dimensions.x = valueOr<double>(dimensions, "x", 1.0);
        config.entity.bounding_box.dimensions.y = valueOr<double>(dimensions, "y", 1.0);
        config.entity.bounding_box.dimensions.z = valueOr<double>(dimensions, "z", 1.0);
      }
    }
    config.entity.include_crosswalk = valueOr<bool>(entity_node, "include_crosswalk", false);
    config.entity.matching_distance = valueOr<double>(entity_node, "matching_distance", 2.55);
    config.entity.routing_graph_type = toRoutingGraphType(
      valueOr<std::string>(entity_node, "routing_graph_type", "VEHICLE_WITH_ROAD_SHOULDER"));
  }

  if (const auto matching_node = root["matching"]) {
    if (const auto layers = matching_node["layers"]) {
      config.matching.layer_lower = false;
      config.matching.layer_upper = false;
      for (const auto & layer : layers) {
        const auto name = layer.as<std::string>();
        if (name == "lower") {
          config.matching.layer_lower = true;
        } else if (name == "upper") {
          config.matching.layer_upper = true;
        } else {
          throw std::invalid_argument("matching.layers must contain 'lower' and/or 'upper'");
        }
      }
    }
    config.matching.probe_bbox_candidates =
      valueOr<bool>(matching_node, "probe_bbox_candidates", true);
    config.matching.use_custom_centerline =
      valueOr<bool>(matching_node, "use_custom_centerline", false);
  }

  validate(config.grid);

  config.grid_json = toJson(config.grid);
  config.run_json = toJson(config.entity, config.matching);
  /// @note nlohmann::json orders object keys, so `dump()` is a canonical form.
  config.grid_config_sha256 = binary_format::sha256OfString(config.grid_json.dump());
  config.run_config_sha256 = binary_format::sha256OfString(config.run_json.dump());

  return config;
}
}  // namespace lanelet_matching_analysis
