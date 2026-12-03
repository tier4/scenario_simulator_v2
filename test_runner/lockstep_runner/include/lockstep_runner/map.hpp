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

// The vector map as psim's Autoware gets it: /map/vector_map, which autoware_map_loader's
// lanelet2_map_loader publishes (projector from map_projection_loader, centerlines rebuilt with
// center_line_resolution / use_waypoints) and every planning and perception node deserializes on its
// own (lanelet2_utils::from_autoware_map_msgs). This is not the map SSv2 holds
// (headless::laneletMap(): traffic_simulator's LaneletLoader rebuilds the centerlines every 2 m from
// the borders), so the Autoware components must get this one.
//
// Lanelet2's id counter (lanelet::utils::getId) is process-global and cannot be reset: the ids of
// the rebuilt centerline points, and hence the bytes of the bin, depend on how many ids the process
// had handed out before. psim's map_loader runs in a fresh container, so make_map_bin gives psim's
// bytes only in a process whose counter is still below the map's largest id (it checks this and
// throws otherwise). In the runner, where SSv2 loads the same map first, use make_map_bin_in_child.

#ifndef LOCKSTEP_RUNNER__MAP_HPP_
#define LOCKSTEP_RUNNER__MAP_HPP_

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <lanelet2_core/LaneletMap.h>

#include <memory>
#include <string>

namespace lockstep_runner
{
// lanelet2_map_loader's parameters (and the map_projection_loader's input) as psim's launch sets them.
struct MapLoaderConfig
{
  std::string lanelet2_map_path;           // the scenario's LogicFile
  std::string map_projector_info_path;     // empty: map_projector_info.yaml next to the map
  double center_line_resolution{5.0};      // [m]
  bool use_waypoints{true};
  bool allow_unsupported_version{true};
};

// Reads center_line_resolution, use_waypoints and allow_unsupported_version from a
// lanelet2_map_loader.param.yaml (autoware_launch's config/map/), every one required.
MapLoaderConfig read_map_loader_config(
  const std::string & param_yaml_path, const std::string & lanelet2_map_path);

// lanelet2_map_loader's on_map_projector_info, in this process: the projector info as
// map_projection_loader reads it (map_projector_info.yaml, or the deprecated lanelet2 map fallback),
// lanelet::load with that projector (the LOCAL type: local_x / local_y and the border realignment),
// the version check, the centerlines rebuilt, and the bin with the map's versions and the given stamp.
// Throws if the process has already generated lanelet ids (see above) unless allow_used_ids.
autoware_map_msgs::msg::LaneletMapBin make_map_bin(
  const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp,
  bool allow_used_ids = false);

// The same, computed by a fresh process (lockstep_runner_map_bin, spawned with posix_spawn: a fork
// would inherit the used counter), the bin passed back through a pipe as CDR.
autoware_map_msgs::msg::LaneletMapBin make_map_bin_in_child(
  const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp);

// Like make_map_bin_in_child, with an optional disk cache directory for serialized LaneletMapBin.
autoware_map_msgs::msg::LaneletMapBin make_map_bin_cached(
  const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp,
  const std::string & cache_dir);

// What each node does with /map/vector_map (lanelet2_utils::from_autoware_map_msgs): a map of its own.
lanelet::LaneletMapPtr map_from_bin(const autoware_map_msgs::msg::LaneletMapBin & bin);
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__MAP_HPP_
