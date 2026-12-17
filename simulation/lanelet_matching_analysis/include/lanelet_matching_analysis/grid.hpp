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

#ifndef LANELET_MATCHING_ANALYSIS__GRID_HPP_
#define LANELET_MATCHING_ANALYSIS__GRID_HPP_

#include <cstdint>
#include <lanelet_matching_analysis/config.hpp>
#include <lanelet_matching_analysis/lanelet_region.hpp>
#include <vector>

namespace lanelet_matching_analysis
{
/// @brief One sampled (x, y) location. The yaw bins are expanded from this at evaluation time.
struct GridPoint
{
  double x;
  double y;
  double z;
  std::uint8_t tier;
  lanelet::Id nearest_lanelet_id;
  float distance_to_lanelet;
};

/**
 * @brief Enumerate the sampling grid.
 *
 * **This is a pure function of the map geometry and `GridConfig`.** No matching result may ever
 * influence which points are produced - adaptive refinement would make two versions sample
 * different points and destroy the very comparison the tool exists to make.
 *
 * Tier assignment: regions are nested (each tier's dilation is larger than the previous one, the
 * last being the whole map bounding box) and so are the lattices (each pitch is an integer
 * multiple of the previous one, both validated by `loadConfig`). A point is emitted at tier `t`
 * when it lies on lattice `t` and falls in region `t` but not in region `t-1`. The tiers are
 * therefore disjoint and every point is sampled exactly once, at the finest applicable pitch.
 *
 * Ordering is fixed as tier ascending, then lattice row (`iy`) ascending, then column (`ix`)
 * ascending. A point's index in this sequence is its `grid_index`, which is the shard key and
 * the join key between dumps.
 */
auto generateGrid(const GridConfig & config, const LaneletRegion & region)
  -> std::vector<GridPoint>;

/// @brief Yaw of bin `yaw_index` in radians, normalized to [0, 2*pi).
auto yawOf(const GridConfig & config, std::size_t yaw_index) -> double;
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__GRID_HPP_
