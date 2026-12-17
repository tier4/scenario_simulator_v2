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

#ifndef LANELET_MATCHING_ANALYSIS__SCHEMA_HPP_
#define LANELET_MATCHING_ANALYSIS__SCHEMA_HPP_

#include <cstddef>
#include <lanelet_matching_analysis/binary_format.hpp>
#include <lanelet_matching_analysis/config.hpp>
#include <lanelet_matching_analysis/evaluate.hpp>
#include <lanelet_matching_analysis/grid.hpp>

namespace lanelet_matching_analysis
{
namespace schema
{
/**
 * @brief Column layout of a `samples` file.
 *
 * Which result groups are present depends on the configuration, which is exactly why the file
 * carries its own column list: a reader discovers the schema instead of assuming it.
 *
 * Columns are grouped by meaning and, within a group, ordered widest-first so that natural
 * alignment introduces almost no padding.
 *
 * Sentinels: every lanelet id column uses `0` for "none" (lanelet ids are always positive).
 */
auto makeSampleLayout(const MatchingConfig & matching) -> binary_format::RecordLayout;

/// @brief Fill the input columns of one sample: yaw bin `yaw_index` of grid point `grid_index`.
auto setInput(
  binary_format::RecordBuffer & record, std::size_t grid_index, std::size_t yaw_index,
  std::size_t yaw_count, const GridPoint & point, double yaw) -> void;

/// @brief Fill the result columns that `makeSampleLayout(matching)` declared.
auto setResult(
  binary_format::RecordBuffer & record, const MatchingConfig & matching,
  const SampleResult & result) -> void;

/// @brief Bits of the `flags` column.
enum Flags : std::uint8_t {
  /// @brief The probe (`findMatchingLanes`) threw.
  kProbeThrew = 1u << 0,
  /// @brief The lower-layer `toLaneletPose` threw.
  kLowerThrew = 1u << 1,
  /// @brief The lower-layer round trip (`toMapPose`) threw; it does so instead of returning null.
  kRoundTripThrew = 1u << 2,
  /// @brief The upper-layer `toCanonicalizedLaneletPose` threw.
  kUpperThrew = 1u << 3,
};
}  // namespace schema
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__SCHEMA_HPP_
