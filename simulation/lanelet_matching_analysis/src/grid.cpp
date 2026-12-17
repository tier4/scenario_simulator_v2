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
#include <lanelet_matching_analysis/grid.hpp>
#include <limits>
#include <stdexcept>
#include <string>

namespace lanelet_matching_analysis
{
auto yawOf(const GridConfig & config, const std::size_t yaw_index) -> double
{
  const auto degrees = config.yaw_offset_deg + 360.0 * static_cast<double>(yaw_index) /
                                                 static_cast<double>(config.yaw_count);
  const auto radians = std::fmod(degrees * M_PI / 180.0, 2.0 * M_PI);
  return radians < 0.0 ? radians + 2.0 * M_PI : radians;
}

auto generateGrid(const GridConfig & config, const LaneletRegion & region) -> std::vector<GridPoint>
{
  if (region.size() == 0) {
    throw std::runtime_error(
      "the activated map contains no lanelet matching grid.region_subtypes; nothing to sample");
  }

  const auto bounds = region.bounds();
  const auto min_x = bounds.min_x - config.map_bbox_margin;
  const auto min_y = bounds.min_y - config.map_bbox_margin;
  const auto max_x = bounds.max_x + config.map_bbox_margin;
  const auto max_y = bounds.max_y + config.map_bbox_margin;

  const auto constant_z = config.z_mode == "constant";

  std::vector<GridPoint> points;

  for (std::size_t tier = 0; tier < config.tiers.size(); ++tier) {
    const auto pitch = config.tiers[tier].pitch;

    /*
      Region `t` is `distance <= dilation[t]`, so "in region t but not in region t-1" is the
      half-open shell `dilation[t-1] < distance <= dilation[t]`. The innermost tier has no
      predecessor, hence a lower bound below zero so that points exactly on a polygon boundary
      (distance 0) are included; the outermost has no dilation and extends to infinity.
    */
    const auto inner = tier == 0 ? -1.0 : *config.tiers[tier - 1].dilation;
    const auto outer =
      config.tiers[tier].dilation.value_or(std::numeric_limits<double>::infinity());

    const auto begin_ix = static_cast<std::int64_t>(std::ceil((min_x - config.origin_x) / pitch));
    const auto end_ix = static_cast<std::int64_t>(std::floor((max_x - config.origin_x) / pitch));
    const auto begin_iy = static_cast<std::int64_t>(std::ceil((min_y - config.origin_y) / pitch));
    const auto end_iy = static_cast<std::int64_t>(std::floor((max_y - config.origin_y) / pitch));

    for (auto iy = begin_iy; iy <= end_iy; ++iy) {
      for (auto ix = begin_ix; ix <= end_ix; ++ix) {
        const auto x = config.origin_x + static_cast<double>(ix) * pitch;
        const auto y = config.origin_y + static_cast<double>(iy) * pitch;

        const auto nearest = region.nearest(x, y);
        if (nearest.distance <= inner or nearest.distance > outer) {
          continue;
        }

        points.push_back(GridPoint{
          x, y, constant_z ? config.z_constant : nearest.z, static_cast<std::uint8_t>(tier),
          nearest.id, static_cast<float>(nearest.distance)});

        if (points.size() > config.max_points) {
          throw std::runtime_error(
            "grid exceeds grid.max_points (" + std::to_string(config.max_points) +
            "); coarsen the pitches or raise the limit");
        }
      }
    }
  }

  return points;
}
}  // namespace lanelet_matching_analysis
