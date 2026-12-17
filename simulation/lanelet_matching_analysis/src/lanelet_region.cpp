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

#include <algorithm>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/index/rtree.hpp>
#include <lanelet_matching_analysis/lanelet_region.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_map.hpp>
#include <utility>

namespace lanelet_matching_analysis
{
namespace bg = boost::geometry;
namespace bgi = boost::geometry::index;

using BoostPoint = bg::model::d2::point_xy<double>;
using BoostPolygon = bg::model::polygon<BoostPoint>;
using BoostBox = bg::model::box<BoostPoint>;
using IndexedBox = std::pair<BoostBox, std::size_t>;

namespace
{
/// @brief A point of the lanelet centerline, kept in full 3D for the altitude lookup.
struct CenterPoint
{
  double x, y, z;
};
}  // namespace

struct LaneletRegion::Impl
{
  lanelet::Ids ids;
  std::vector<BoostPolygon> polygons;
  std::vector<std::vector<CenterPoint>> centerlines;
  bgi::rtree<IndexedBox, bgi::quadratic<16>> rtree;
  Bounds2d bounds;
};

LaneletRegion::LaneletRegion(const std::vector<std::string> & subtypes)
: impl_(std::make_unique<Impl>())
{
  namespace lanelet_map = traffic_simulator::lanelet_wrapper::lanelet_map;

  const auto all_ids = lanelet_map::laneletIds();
  if (subtypes.empty()) {
    impl_->ids = all_ids;
  } else {
    for (const auto & subtype : subtypes) {
      const auto filtered = lanelet_map::filterLaneletIds(all_ids, subtype.c_str());
      impl_->ids.insert(impl_->ids.end(), filtered.begin(), filtered.end());
    }
  }
  /*
    Sorting and de-duplicating makes the index order a pure function of the map, independent of
    the order the subtypes happen to be listed in the configuration file. Every downstream
    tie-break relies on this.
  */
  std::sort(impl_->ids.begin(), impl_->ids.end());
  impl_->ids.erase(std::unique(impl_->ids.begin(), impl_->ids.end()), impl_->ids.end());

  impl_->polygons.reserve(impl_->ids.size());
  impl_->centerlines.reserve(impl_->ids.size());

  std::vector<IndexedBox> indexed_boxes;
  indexed_boxes.reserve(impl_->ids.size());

  BoostBox bounds;
  bg::assign_inverse(bounds);

  for (std::size_t index = 0; index < impl_->ids.size(); ++index) {
    const auto lanelet_id = impl_->ids.at(index);

    BoostPolygon polygon;
    for (const auto & point : lanelet_map::laneletPolygon(lanelet_id)) {
      bg::append(polygon.outer(), BoostPoint(point.x, point.y));
    }
    /*
      `laneletPolygon` returns the left bound followed by the reversed right bound: neither closed
      nor guaranteed clockwise. `bg::correct` closes the ring and fixes its orientation, which
      point-in-polygon tests - and therefore a zero distance for interior points - depend on.
    */
    bg::correct(polygon);
    impl_->polygons.push_back(std::move(polygon));

    std::vector<CenterPoint> centerline;
    for (const auto & point : lanelet_map::centerPoints(lanelet_id)) {
      centerline.push_back(CenterPoint{point.x, point.y, point.z});
    }
    impl_->centerlines.push_back(std::move(centerline));

    const auto box = bg::return_envelope<BoostBox>(impl_->polygons.back());
    indexed_boxes.emplace_back(box, index);
    bg::expand(bounds, box);
  }

  impl_->rtree = bgi::rtree<IndexedBox, bgi::quadratic<16>>(indexed_boxes);
  if (not impl_->ids.empty()) {
    impl_->bounds = Bounds2d{
      bounds.min_corner().x(), bounds.min_corner().y(), bounds.max_corner().x(),
      bounds.max_corner().y()};
  }
}

LaneletRegion::~LaneletRegion() = default;

auto LaneletRegion::nearest(const double x, const double y) const -> NearestLanelet
{
  if (impl_->ids.empty()) {
    return NearestLanelet{};
  }

  const BoostPoint query_point(x, y);

  NearestLanelet result;
  std::size_t best_index = 0;

  /*
    The rtree walks its entries in order of increasing *bounding box* distance, which is a lower
    bound on the polygon distance. Once that lower bound exceeds the best polygon distance found
    so far, no later entry can improve on it, so the walk can stop. This yields the exact nearest
    polygon while touching only a handful of entries.
  */
  for (auto it = impl_->rtree.qbegin(bgi::nearest(query_point, impl_->rtree.size()));
       it != impl_->rtree.qend(); ++it) {
    if (bg::distance(query_point, it->first) > result.distance) {
      break;
    }
    const auto polygon_distance = bg::distance(query_point, impl_->polygons.at(it->second));
    const auto candidate_id = impl_->ids.at(it->second);
    if (
      polygon_distance < result.distance or
      (polygon_distance == result.distance and candidate_id < result.id)) {
      result.distance = polygon_distance;
      result.id = candidate_id;
      best_index = it->second;
    }
  }

  /// @note Altitude is taken from the nearest point on the winning lanelet's centerline.
  const auto & centerline = impl_->centerlines.at(best_index);
  if (centerline.empty()) {
    result.z = 0.0;
  } else if (centerline.size() == 1) {
    result.z = centerline.front().z;
  } else {
    auto best_squared_distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < centerline.size(); ++i) {
      const auto & from = centerline.at(i);
      const auto & to = centerline.at(i + 1);
      const auto dx = to.x - from.x;
      const auto dy = to.y - from.y;
      const auto squared_length = dx * dx + dy * dy;
      const auto ratio =
        squared_length > 0.0
          ? std::clamp(((x - from.x) * dx + (y - from.y) * dy) / squared_length, 0.0, 1.0)
          : 0.0;
      const auto projected_x = from.x + ratio * dx;
      const auto projected_y = from.y + ratio * dy;
      const auto squared_distance =
        (x - projected_x) * (x - projected_x) + (y - projected_y) * (y - projected_y);
      if (squared_distance < best_squared_distance) {
        best_squared_distance = squared_distance;
        result.z = from.z + ratio * (to.z - from.z);
      }
    }
  }

  return result;
}

auto LaneletRegion::bounds() const -> Bounds2d { return impl_->bounds; }

auto LaneletRegion::size() const -> std::size_t { return impl_->ids.size(); }
}  // namespace lanelet_matching_analysis
