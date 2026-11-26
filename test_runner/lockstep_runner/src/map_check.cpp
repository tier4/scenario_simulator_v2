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

// Compares the runner's vector map with psim's /map/vector_map (a window's psim mcap):
//   - the bin make_map_bin gives (--mode fresh: in this process before anything; child:
//     make_map_bin_in_child; burn:N: after taking N lanelet ids; ssv2-first: after SSv2's
//     LaneletLoader::load of the same map, as in the runner, with allow_used_ids; ssv2-then-child:
//     make_map_bin_in_child after SSv2's load, the runner's way), byte for byte;
//   - the centerlines of that bin, and of SSv2's map (LaneletLoader::load = headless::laneletMap(),
//     with --ssv2, headless builds only), against psim's, lanelet by lanelet.
//
//   lockstep_runner_map_check --map <osm> --loader-params <lanelet2_map_loader.param.yaml>
//     --psim-mcap <scenario_0.mcap> [--mode fresh|child|burn:N|ssv2-first|ssv2-then-child] [--ssv2]
//     [--out-bin <file>] [--ssv2-out-bin <file>]
// --out-bin / --ssv2-out-bin write the bin (SSv2's through lanelet::utils::conversion::toBinMsg, as
// smoke.cpp does) as CDR, for lockstep_runner_prediction_check --map-bin.

#include "lockstep_runner/map.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Point.h>

#ifdef LOCKSTEP_RUNNER_MAP_CHECK_SSV2
#include <traffic_simulator/lanelet_wrapper/lanelet_loader.hpp>
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware_map_msgs::msg::LaneletMapBin;

LaneletMapBin read_psim_map(const std::string & path)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = path;
  storage.storage_id = "mcap";
  rosbag2_cpp::Reader reader;
  reader.open(storage);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {"/map/vector_map"};
  reader.set_filter(filter);
  if (!reader.has_next()) throw std::runtime_error("no /map/vector_map in " + path);
  rclcpp::SerializedMessage serialized(*reader.read_next()->serialized_data);
  LaneletMapBin map;
  rclcpp::Serialization<LaneletMapBin>().deserialize_message(&serialized, &map);
  return map;
}

void write_bin(const std::string & path, const LaneletMapBin & bin)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<LaneletMapBin>().serialize_message(&bin, &serialized);
  const auto & raw = serialized.get_rcl_serialized_message();
  std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char *>(raw.buffer), static_cast<std::streamsize>(raw.buffer_length));
}

void compare_bins(const LaneletMapBin & psim, const LaneletMapBin & ours)
{
  const auto & a = psim.data;
  const auto & b = ours.data;
  const auto mismatch = std::mismatch(a.begin(), a.end(), b.begin(), b.end());
  std::cout << "bin data: psim " << a.size() << " bytes, ours " << b.size() << " bytes, "
            << (a == b ? "IDENTICAL" : "differ from byte " + std::to_string(mismatch.first - a.begin())) << '\n';
  std::cout << "version_map_format: psim '" << psim.version_map_format << "' ours '" << ours.version_map_format
            << "'; version_map: psim '" << psim.version_map << "' ours '" << ours.version_map << "'; name_map: psim '"
            << psim.name_map << "' ours '" << ours.name_map << "'; frame_id: psim '" << psim.header.frame_id
            << "' ours '" << ours.header.frame_id << "'\n";
}

double percentile(std::vector<double> v, double q)
{
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1) + 0.5)];
}

// Lanelet by lanelet: the centerline's point count, whether the points are the same (coordinates,
// bit for bit), and the distance of each candidate point to psim's centerline (2D) and back.
void compare_centerlines(const std::string & label, const lanelet::LaneletMap & psim, const lanelet::LaneletMap & cand)
{
  size_t lanelets = 0, missing = 0, same_count = 0, identical = 0, same_ids = 0;
  size_t psim_points = 0, cand_points = 0;
  std::vector<double> to_psim, to_cand, lanelet_max;
  for (const auto & p : psim.laneletLayer) {
    ++lanelets;
    if (!cand.laneletLayer.exists(p.id())) {
      ++missing;
      continue;
    }
    const auto c = cand.laneletLayer.get(p.id());
    const auto pc = p.centerline();
    const auto cc = c.centerline();
    psim_points += pc.size();
    cand_points += cc.size();
    if (pc.id() == cc.id()) ++same_ids;
    if (pc.size() == cc.size()) {
      ++same_count;
      bool same = true;
      for (size_t i = 0; i < pc.size() && same; ++i) {
        same = pc[i].x() == cc[i].x() && pc[i].y() == cc[i].y() && pc[i].z() == cc[i].z();
      }
      if (same) ++identical;
    }
    double worst = 0.0;
    const auto pc2 = lanelet::utils::to2D(pc);
    const auto cc2 = lanelet::utils::to2D(cc);
    for (const auto & point : cc2) {
      const double d = lanelet::geometry::distance2d(point, pc2);
      to_psim.push_back(d);
      worst = std::max(worst, d);
    }
    for (const auto & point : pc2) {
      const double d = lanelet::geometry::distance2d(point, cc2);
      to_cand.push_back(d);
      worst = std::max(worst, d);
    }
    lanelet_max.push_back(worst);
  }
  std::printf(
    "%s vs psim: lanelets %zu (missing %zu), same point count %zu, identical points %zu, same centerline id %zu; "
    "points psim %zu, %s %zu\n",
    label.c_str(), lanelets, missing, same_count, identical, same_ids, psim_points, label.c_str(), cand_points);
  std::printf(
    "  distance [m] of its points to psim's centerline: p50 %.4g p95 %.4g p99 %.4g max %.4g; psim's points to it: "
    "p50 %.4g p95 %.4g max %.4g; per-lanelet max: p50 %.4g p95 %.4g max %.4g; lanelets over 0.01 m: %zu, over 0.1 m: %zu\n",
    percentile(to_psim, 0.5), percentile(to_psim, 0.95), percentile(to_psim, 0.99), percentile(to_psim, 1.0),
    percentile(to_cand, 0.5), percentile(to_cand, 0.95), percentile(to_cand, 1.0), percentile(lanelet_max, 0.5),
    percentile(lanelet_max, 0.95), percentile(lanelet_max, 1.0),
    static_cast<size_t>(std::count_if(lanelet_max.begin(), lanelet_max.end(), [](double d) { return d > 0.01; })),
    static_cast<size_t>(std::count_if(lanelet_max.begin(), lanelet_max.end(), [](double d) { return d > 0.1; })));
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    std::string map, loader_params, psim_mcap, mode = "fresh", out_bin, ssv2_out_bin;
    bool ssv2 = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--ros-args") break;
      if (arg == "--ssv2") {
        ssv2 = true;
        continue;
      }
      if (i + 1 >= argc) throw std::runtime_error("no value for " + arg);
      const std::string value = argv[++i];
      if (arg == "--map") map = value;
      else if (arg == "--loader-params") loader_params = value;
      else if (arg == "--psim-mcap") psim_mcap = value;
      else if (arg == "--mode") mode = value;
      else if (arg == "--out-bin") out_bin = value;
      else if (arg == "--ssv2-out-bin") ssv2_out_bin = value;
      else throw std::runtime_error("unknown option " + arg);
    }
    if (map.empty() || loader_params.empty() || psim_mcap.empty()) {
      throw std::runtime_error("--map, --loader-params and --psim-mcap are required");
    }
    using Clock = std::chrono::steady_clock;
    const auto seconds = [](Clock::duration d) { return std::chrono::duration<double>(d).count(); };
    const auto config = lockstep_runner::read_map_loader_config(loader_params, map);
    std::cout << "loader params: center_line_resolution " << config.center_line_resolution << ", use_waypoints "
              << config.use_waypoints << ", allow_unsupported_version " << config.allow_unsupported_version << '\n';

    // SSv2's load takes lanelet ids, so it comes first only in ssv2-first (the runner's order).
    lanelet::LaneletMapPtr ssv2_map;
    const auto load_ssv2 = [&] {
#ifdef LOCKSTEP_RUNNER_MAP_CHECK_SSV2
      const auto t = Clock::now();
      ssv2_map = traffic_simulator::lanelet_wrapper::LaneletLoader::load(map);
      std::cout << "SSv2 LaneletLoader::load: " << seconds(Clock::now() - t) << " s\n";
#else
      throw std::runtime_error("--ssv2 and ssv2-first need a headless build");
#endif
    };
    if (mode == "ssv2-first" || mode == "ssv2-then-child") load_ssv2();

    builtin_interfaces::msg::Time stamp;
    const auto t0 = Clock::now();
    LaneletMapBin ours;
    if (mode == "fresh") {
      ours = lockstep_runner::make_map_bin(config, stamp);
    } else if (mode == "child" || mode == "ssv2-then-child") {
      ours = lockstep_runner::make_map_bin_in_child(config, stamp);
    } else if (mode.rfind("burn:", 0) == 0) {
      const long n = std::stol(mode.substr(5));
      for (long i = 0; i < n; ++i) lanelet::utils::getId();
      ours = lockstep_runner::make_map_bin(config, stamp, true);
    } else if (mode == "ssv2-first") {
      try {
        lockstep_runner::make_map_bin(config, stamp);
        std::cout << "make_map_bin after SSv2's load did NOT refuse\n";
      } catch (const std::exception & e) {
        std::cout << "make_map_bin after SSv2's load refused: " << e.what() << '\n';
      }
      ours = lockstep_runner::make_map_bin(config, stamp, true);
    } else {
      throw std::runtime_error("unknown mode " + mode);
    }
    std::cout << "mode " << mode << ": made the bin in " << seconds(Clock::now() - t0) << " s\n";
    if (ssv2 && !ssv2_map) load_ssv2();

    const auto psim = read_psim_map(psim_mcap);
    compare_bins(psim, ours);
    if (!out_bin.empty()) write_bin(out_bin, ours);

    const auto psim_map = lockstep_runner::map_from_bin(psim);
    const auto our_map = lockstep_runner::map_from_bin(ours);
    std::cout << "psim map: lanelets " << psim_map->laneletLayer.size() << ", points " << psim_map->pointLayer.size()
              << ", line strings " << psim_map->lineStringLayer.size() << "; ours: lanelets " << our_map->laneletLayer.size()
              << ", points " << our_map->pointLayer.size() << ", line strings " << our_map->lineStringLayer.size() << '\n';
    compare_centerlines("ours", *psim_map, *our_map);
    if (ssv2_map) {
      std::cout << "SSv2 map: lanelets " << ssv2_map->laneletLayer.size() << ", points " << ssv2_map->pointLayer.size()
                << ", line strings " << ssv2_map->lineStringLayer.size() << '\n';
      compare_centerlines("ssv2", *psim_map, *ssv2_map);
      if (!ssv2_out_bin.empty()) {
        LaneletMapBin bin;
        lanelet::utils::conversion::toBinMsg(ssv2_map, &bin);
        bin.header.frame_id = "map";
        write_bin(ssv2_out_bin, bin);
      }
    }
  } catch (const std::exception & error) {
    std::cerr << "error: " << error.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
