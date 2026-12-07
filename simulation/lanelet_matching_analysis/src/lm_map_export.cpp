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
 * @file lm_map_export.cpp
 * @brief Export the lanelet adjacency `compare.py` needs as `map.json`.
 *
 * With it, `compare.py` can classify a lanelet change as ADJACENT or DISTANT without linking
 * lanelet2 itself.
 */

#include <fstream>
#include <iostream>
#include <lanelet_matching_analysis/binary_format.hpp>
#include <lanelet_matching_analysis/cli.hpp>
#include <lanelet_matching_analysis/evaluate.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_map.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>

using namespace lanelet_matching_analysis;  // NOLINT

namespace
{
namespace lanelet_map = traffic_simulator::lanelet_wrapper::lanelet_map;
namespace lanelet_wrapper_pose = traffic_simulator::lanelet_wrapper::pose;

auto centroidOf(const std::vector<geometry_msgs::msg::Point> & points) -> nlohmann::json
{
  if (points.empty()) {
    return {0.0, 0.0, 0.0};
  }
  double x = 0.0, y = 0.0, z = 0.0;
  for (const auto & point : points) {
    x += point.x;
    y += point.y;
    z += point.z;
  }
  const auto count = static_cast<double>(points.size());
  return {x / count, y / count, z / count};
}
}  // namespace

int main(int argc, char * argv[])
{
  const cli::Arguments arguments{argc, argv};

  const auto map_path = arguments.value("--map", "");
  const auto output_directory = arguments.value("--out", "");
  const auto use_custom_centerline = arguments.value("--use-custom-centerline", "false") == "true";

  if (map_path.empty() or output_directory.empty()) {
    std::cerr << "usage: lm_map_export --map <lanelet2_map.osm> --out <dir>\n"
                 "                     [--use-custom-centerline true|false]\n";
    return 1;
  }

  /// @note Same reason as lm_dump: the centerline variant must be pinned before the map loads.
  cli::initRos(argc, argv, use_custom_centerline);

  const auto lanelet_ids = activateMap(map_path);
  const auto routing_graph_type = traffic_simulator::RoutingConfiguration().routing_graph_type;

  auto lanelets = nlohmann::json::array();
  for (const auto lanelet_id : lanelet_ids) {
    /*
      `include_opposite_direction = true` is unimplemented upstream and throws, so only
      same-direction neighbours are recorded. compare.py treats adjacency as undirected and
      unions both sides, which recovers the symmetric relation anyway.
    */
    lanelets.push_back({
      {"id", lanelet_id},
      {"centroid", centroidOf(lanelet_map::centerPoints(lanelet_id))},
      {"next_ids", lanelet_map::nextLaneletIds(lanelet_id)},
      {"previous_ids", lanelet_map::previousLaneletIds(lanelet_id)},
      {"left_ids", lanelet_wrapper_pose::leftLaneletIds(lanelet_id, routing_graph_type, false)},
      {"right_ids", lanelet_wrapper_pose::rightLaneletIds(lanelet_id, routing_graph_type, false)},
    });
  }

  const nlohmann::json document{
    {"schema_version", 1},
    {"map_path", std::filesystem::absolute(map_path).string()},
    {"map_file_sha256", binary_format::sha256OfFile(map_path)},
    {"use_custom_centerline", use_custom_centerline},
    {"lanelets", lanelets},
  };

  std::filesystem::create_directories(output_directory);
  const auto json_path = std::filesystem::path{output_directory} / "map.json";
  {
    std::ofstream stream{json_path};
    stream << document.dump(1, '\t') << "\n";
  }
  std::cout << "wrote " << json_path.string() << " (" << lanelets.size() << " lanelets)\n";

  rclcpp::shutdown();
  return 0;
}
