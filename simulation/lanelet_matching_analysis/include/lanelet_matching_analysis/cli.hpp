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

#ifndef LANELET_MATCHING_ANALYSIS__CLI_HPP_
#define LANELET_MATCHING_ANALYSIS__CLI_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace lanelet_matching_analysis
{
namespace cli
{
/// @brief Minimal `--name value` / `--flag` argument reader, shared by the tools.
class Arguments
{
public:
  Arguments(int argc, char * argv[]);

  [[nodiscard]] auto value(const std::string & name, const std::string & fallback) const
    -> std::string;

  [[nodiscard]] auto has(const std::string & name) const -> bool;

private:
  std::vector<std::string> tokens_;
};

/**
 * @brief Initialize rclcpp with `use_custom_centerline` pinned, before the map is ever loaded.
 *
 * traffic_simulator reads that parameter through `common::getParameterNode()`, which initializes
 * rclcpp with an empty argv if nobody has done so yet - silently discarding any override and
 * falling back to the legacy default. Flipping it regenerates every centerline, and therefore
 * every `s` and `offset` on the map, so it must be pinned here, first. An explicit
 * `--ros-args -p use_custom_centerline:=...` on the command line still wins.
 *
 * @param domain_id Overrides `ROS_DOMAIN_ID` when set; see `shardDomainId`.
 */
auto initRos(
  int argc, char * argv[], bool use_custom_centerline,
  std::optional<std::size_t> domain_id = std::nullopt) -> void;

/// @brief `{commit sha, dirty}` of the checkout this tool was built from; `{"unknown", false}`
///        when git is unavailable.
auto gitDescribe() -> std::pair<std::string, bool>;

auto architecture() -> std::string;

auto compiler() -> std::string;

auto buildType() -> std::string;

/// @brief ISO 8601 UTC timestamp, second resolution.
auto timestampUtc() -> std::string;

/// @brief `index` zero-padded to the width of `count - 1`, so shard files sort lexicographically.
auto zeroPadded(std::size_t index, std::size_t count) -> std::string;

/**
 * @brief The ROS domain a shard runs in: a different one for every shard of a run.
 *
 * Nothing here communicates. traffic_simulator only needs a node to read parameters through
 * (`common::getParameterNode()`), but every node is a DDS participant, and participants in one
 * domain discover each other. That node is a function-local static, so its participant is only
 * torn down on the way out of the process, and Fast DDS 2.6 can crash there when discovery
 * traffic from another participant arrives mid-teardown: a listener thread dereferences an
 * endpoint that is already gone (`EDP::unpairWriterProxy`). With 32 shards in one domain that
 * happened to about one process in 200 - after its output was complete, but the exit status
 * still failed the run. A shard alone in its domain receives no such traffic.
 *
 * Counted down from 101, the largest id clear of Linux's ephemeral port range, so that shard 0
 * stays out of the domain 0 most ROS setups use.
 */
auto shardDomainId(std::size_t shard_index) -> std::size_t;
}  // namespace cli
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__CLI_HPP_
