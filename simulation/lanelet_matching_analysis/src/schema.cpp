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

#include <lanelet_matching_analysis/schema.hpp>

namespace lanelet_matching_analysis
{
namespace schema
{
auto makeSampleLayout(const MatchingConfig & matching) -> binary_format::RecordLayout
{
  using binary_format::DType;

  binary_format::RecordLayout layout;

  // ---- input: a pure function of the map geometry and the grid configuration ---------------
  layout.add("sample_id", DType::u8)
    .add("grid_index", DType::u8)
    .add("x", DType::f8)
    .add("y", DType::f8)
    .add("z", DType::f8)
    .add("yaw", DType::f8)
    .add("nearest_lanelet_id", DType::i8)
    .add("dist_to_lanelet", DType::f4)
    .add("yaw_index", DType::u1)
    .add("tier", DType::u1);

  // ---- lower layer: lanelet_wrapper::pose::toLaneletPose, pre-canonicalization -------------
  if (matching.layer_lower) {
    layout.add("lw_lanelet_id", DType::i8)
      .add("lw_s", DType::f8)
      .add("lw_offset", DType::f8)
      .add("lw_matched", DType::u1);
  }

  // ---- upper layer: traffic_simulator::pose::toCanonicalizedLaneletPose ---------------------
  if (matching.layer_upper) {
    layout.add("cz_lanelet_id", DType::i8)
      .add("cz_s", DType::f8)
      .add("cz_offset", DType::f8)
      .add("cz_matched", DType::u1);
  }

  layout.add("flags", DType::u1);

  layout.finalize();
  return layout;
}

auto setInput(
  binary_format::RecordBuffer & record, const std::size_t grid_index, const std::size_t yaw_index,
  const std::size_t yaw_count, const GridPoint & point, const double yaw) -> void
{
  record.set("sample_id", grid_index * yaw_count + yaw_index);
  record.set("grid_index", grid_index);
  record.set("yaw_index", yaw_index);
  record.set("tier", point.tier);
  record.set("x", point.x);
  record.set("y", point.y);
  record.set("z", point.z);
  record.set("yaw", yaw);
  record.set("nearest_lanelet_id", point.nearest_lanelet_id);
  record.set("dist_to_lanelet", point.distance_to_lanelet);
}

auto setResult(
  binary_format::RecordBuffer & record, const MatchingConfig & matching,
  const SampleResult & result) -> void
{
  if (matching.layer_lower) {
    record.set("lw_matched", result.lw_matched);
    record.set("lw_lanelet_id", result.lw_lanelet_id);
    record.set("lw_s", result.lw_s);
    record.set("lw_offset", result.lw_offset);
  }
  if (matching.layer_upper) {
    record.set("cz_matched", result.cz_matched);
    record.set("cz_lanelet_id", result.cz_lanelet_id);
    record.set("cz_s", result.cz_s);
    record.set("cz_offset", result.cz_offset);
  }
  record.set("flags", result.flags);
}
}  // namespace schema
}  // namespace lanelet_matching_analysis
