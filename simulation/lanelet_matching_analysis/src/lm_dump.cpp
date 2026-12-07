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

/**
 * @file lm_dump.cpp
 * @brief Exhaustively evaluate lane matching over a sampling grid and write a samples file.
 */

#include <chrono>
#include <iostream>
#include <lanelet_matching_analysis/binary_format.hpp>
#include <lanelet_matching_analysis/cli.hpp>
#include <lanelet_matching_analysis/evaluate.hpp>
#include <lanelet_matching_analysis/grid.hpp>
#include <lanelet_matching_analysis/schema.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <traffic_simulator/data_type/lanelet_pose.hpp>
#include <vector>

using namespace lanelet_matching_analysis;  // NOLINT

namespace
{
auto usage() -> int
{
  std::cerr
    << "usage: lm_dump --map <lanelet2_map.osm> --config <grid_config.yaml> --out <dir>\n"
       "               [--shard i/N] [--grid-only] [--git-sha <sha>]\n"
       "\n"
       "  --shard i/N   evaluate only grid points with (grid_index % N == i). Shards are the\n"
       "                supported form of parallelism; run N processes and read the resulting\n"
       "                samples.part-*.bin together with reader.py. Shard i runs in ROS domain\n"
       "                101 - i % 102, overriding ROS_DOMAIN_ID, so shards never see each other.\n"
       "  --grid-only   write the input columns only, without evaluating any matching API.\n";
  return 1;
}
}  // namespace

int main(int argc, char * argv[])
{
  const cli::Arguments arguments{argc, argv};

  const auto map_path = arguments.value("--map", "");
  const auto config_path = arguments.value("--config", "");
  const auto output_directory = arguments.value("--out", "");

  if (map_path.empty() or config_path.empty() or output_directory.empty()) {
    return usage();
  }

  auto config = loadConfig(config_path);

  const auto grid_only = arguments.has("--grid-only");
  if (grid_only) {
    config.matching.layer_lower = false;
    config.matching.layer_upper = false;
    config.matching.probe_bbox_candidates = false;
  }

  std::size_t shard_index = 0;
  std::size_t shard_count = 1;
  if (const auto shard = arguments.value("--shard", ""); not shard.empty()) {
    const auto separator = shard.find('/');
    if (separator == std::string::npos) {
      return usage();
    }
    shard_index = std::stoul(shard.substr(0, separator));
    shard_count = std::stoul(shard.substr(separator + 1));
    if (shard_count == 0 or shard_index >= shard_count) {
      std::cerr << "lm_dump: --shard i/N requires 0 <= i < N\n";
      return 1;
    }
  }

  cli::initRos(argc, argv, config.matching.use_custom_centerline, cli::shardDomainId(shard_index));

  const auto started_at = std::chrono::steady_clock::now();

  const auto lanelet_ids = activateMap(map_path);
  const LaneletRegion region{config.grid.region_subtypes};
  const auto grid = generateGrid(config.grid, region);
  const auto bounds = region.bounds();
  const auto [git_sha, git_dirty] = cli::gitDescribe();

  const nlohmann::json meta{
    {"tool", "lm_dump"},
    {"tool_version", "0.1.0"},
    {"git_sha", arguments.value("--git-sha", git_sha)},
    {"git_dirty", git_dirty},
    {"map_path", std::filesystem::absolute(map_path).string()},
    {"map_file_sha256", binary_format::sha256OfFile(map_path)},
    {"grid_config_sha256", config.grid_config_sha256},
    {"run_config_sha256", config.run_config_sha256},
    {"grid_config", config.grid_json},
    {"run_config", config.run_json},
    {"grid_point_count", grid.size()},
    {"lanelet_count", lanelet_ids.size()},
    {"region_polygon_count", region.size()},
    {"map_bounds",
     {{"min_x", bounds.min_x},
      {"min_y", bounds.min_y},
      {"max_x", bounds.max_x},
      {"max_y", bounds.max_y}}},
    {"use_custom_centerline", config.matching.use_custom_centerline},
    {"consider_pose_by_road_slope",
     traffic_simulator::CanonicalizedLaneletPose::getConsiderPoseByRoadSlope()},
    {"runner_arch", cli::architecture()},
    {"compiler", cli::compiler()},
    {"build_type", cli::buildType()},
    {"timestamp_utc", cli::timestampUtc()},
    {"shard", {{"index", shard_index}, {"count", shard_count}}},
  };

  const auto layout = schema::makeSampleLayout(config.matching);

  const auto output_path =
    std::filesystem::path{output_directory} /
    (shard_count == 1 ? "samples.bin"
                      : "samples.part-" + cli::zeroPadded(shard_index, shard_count) + ".bin");

  binary_format::Writer writer{output_path, "samples", layout, meta};
  binary_format::RecordBuffer record{layout};

  const auto yaw_count = config.grid.yaw_count;
  std::vector<double> yaws;
  for (std::size_t yaw_index = 0; yaw_index < yaw_count; ++yaw_index) {
    yaws.push_back(yawOf(config.grid, yaw_index));
  }

  std::size_t evaluated_points = 0;

  /// @note Sharding on grid_index keeps all yaw bins of a point in the same process, which
  ///       reuses the same lanelet neighbourhood across the eight evaluations.
  for (auto grid_index = shard_index; grid_index < grid.size(); grid_index += shard_count) {
    const auto & point = grid[grid_index];

    for (std::size_t yaw_index = 0; yaw_index < yaw_count; ++yaw_index) {
      record.clear();
      schema::setInput(record, grid_index, yaw_index, yaw_count, point, yaws[yaw_index]);
      if (not grid_only) {
        const auto pose = makeMapPose(point.x, point.y, point.z, yaws[yaw_index]);
        schema::setResult(record, config.matching, evaluate(pose, config.entity, config.matching));
      }
      writer.append(record.data());
    }

    if (++evaluated_points % 20000 == 0) {
      std::cerr << "\rlm_dump[" << shard_index << "/" << shard_count << "] " << evaluated_points
                << " points" << std::flush;
    }
  }

  writer.close();

  const auto elapsed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at).count();

  std::cerr << "\rlm_dump[" << shard_index << "/" << shard_count << "] wrote "
            << writer.recordCount() << " samples from " << evaluated_points << " points to "
            << output_path.string() << " in " << elapsed << " s\n";

  rclcpp::shutdown();
  return 0;
}
