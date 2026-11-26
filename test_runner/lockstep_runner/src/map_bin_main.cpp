// Copyright 2026 TIER IV, Inc. All rights reserved.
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

// lockstep_runner_map_bin: make_map_bin in a fresh process (lanelet's id counter untouched), the
// LaneletMapBin written to stdout as CDR. make_map_bin_in_child spawns it.
//
//   lockstep_runner_map_bin --map <lanelet2_map.osm> --center-line-resolution <m> --use-waypoints true|false
//     --allow-unsupported-version true|false --stamp <sec>:<nanosec> [--projector-info <yaml>]

#include "lockstep_runner/map.hpp"

#include <unistd.h>

#include <cstdio>
#include <stdexcept>
#include <string>

namespace lockstep_runner
{
void write_map_bin(int fd, const autoware_map_msgs::msg::LaneletMapBin & bin);
}

int main(int argc, char ** argv)
{
  try {
    lockstep_runner::MapLoaderConfig config;
    builtin_interfaces::msg::Time stamp;
    bool have_map = false, have_resolution = false, have_waypoints = false, have_allow = false;
    const auto boolean = [](const std::string & v) {
      if (v != "true" && v != "false") throw std::runtime_error("expected true or false, not " + v);
      return v == "true";
    };
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (i + 1 >= argc) throw std::runtime_error("no value for " + arg);
      const std::string value = argv[++i];
      if (arg == "--map") config.lanelet2_map_path = value, have_map = true;
      else if (arg == "--center-line-resolution") config.center_line_resolution = std::stod(value), have_resolution = true;
      else if (arg == "--use-waypoints") config.use_waypoints = boolean(value), have_waypoints = true;
      else if (arg == "--allow-unsupported-version") config.allow_unsupported_version = boolean(value), have_allow = true;
      else if (arg == "--projector-info") config.map_projector_info_path = value;
      else if (arg == "--stamp") {
        const auto colon = value.find(':');
        if (colon == std::string::npos) throw std::runtime_error("--stamp takes <sec>:<nanosec>");
        stamp.sec = std::stoi(value.substr(0, colon));
        stamp.nanosec = static_cast<uint32_t>(std::stoul(value.substr(colon + 1)));
      } else throw std::runtime_error("unknown option " + arg);
    }
    if (!have_map || !have_resolution || !have_waypoints || !have_allow) {
      throw std::runtime_error("--map, --center-line-resolution, --use-waypoints and --allow-unsupported-version are required");
    }
    lockstep_runner::write_map_bin(STDOUT_FILENO, lockstep_runner::make_map_bin(config, stamp));
  } catch (const std::exception & error) {
    std::fprintf(stderr, "lockstep_runner_map_bin: %s\n", error.what());
    return 1;
  }
  return 0;
}
