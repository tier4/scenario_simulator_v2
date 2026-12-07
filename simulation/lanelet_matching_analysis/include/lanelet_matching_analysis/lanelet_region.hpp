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

#ifndef LANELET_MATCHING_ANALYSIS__LANELET_REGION_HPP_
#define LANELET_MATCHING_ANALYSIS__LANELET_REGION_HPP_

#include <lanelet2_core/primitives/Lanelet.h>

#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace lanelet_matching_analysis
{
/// @brief Result of a nearest-lanelet query. `id == 0` means "no lanelet on the map".
struct NearestLanelet
{
  lanelet::Id id = 0;
  /// @brief 2D distance to the lanelet polygon; 0.0 when the query point is inside it.
  double distance = std::numeric_limits<double>::infinity();
  /// @brief Altitude of the nearest point on that lanelet's centerline.
  double z = 0.0;
};

/// @brief Axis-aligned 2D bounds, in map coordinates.
struct Bounds2d
{
  double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
};

/**
 * @brief Spatial index over the lanelet polygons of the currently activated map.
 *
 * This is the geometric half of the grid definition: tier membership and sample altitude are both
 * decided by `nearest()`, a deterministic function of the map geometry alone - no matching result
 * ever feeds back into it.
 *
 * `LaneletWrapper` must be activated before construction.
 */
class LaneletRegion
{
public:
  /// @param subtypes Lanelet `subtype` attribute values that define the region
  ///                 (e.g. `{"road", "crosswalk", "walkway", "road_shoulder"}`).
  ///                 An empty vector means "every lanelet on the map".
  explicit LaneletRegion(const std::vector<std::string> & subtypes);

  ~LaneletRegion();

  /// @brief Nearest indexed lanelet, with the altitude of the nearest point on its centerline.
  /// @note Ties are broken by the lowest lanelet id so the result never depends on index order.
  [[nodiscard]] auto nearest(double x, double y) const -> NearestLanelet;

  /// @brief Union of all indexed lanelet polygon bounds.
  [[nodiscard]] auto bounds() const -> Bounds2d;

  [[nodiscard]] auto size() const -> std::size_t;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__LANELET_REGION_HPP_
