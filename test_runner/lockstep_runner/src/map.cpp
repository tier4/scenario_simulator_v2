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

// make_map_bin follows autoware_map_loader's Lanelet2MapLoaderNode (on_map_projector_info, load_map,
// create_map_bin_msg, and LocalProjector) and map_projection_loader's load_map_projector_info, in
// pilot-auto.x2.e2e-20261117 (core dc534500). Keep it in step with them;
// lockstep_runner_map_check compares the result with psim's /map/vector_map byte for byte.

#include "lockstep_runner/map.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <autoware/geography_utils/lanelet2_projector.hpp>
#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware/map_projection_loader/load_info_from_lanelet2_map.hpp>
#include <autoware/map_projection_loader/map_projection_loader.hpp>
#include <autoware_lanelet2_extension/io/autoware_osm_parser.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_lanelet2_extension/version.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <yaml-cpp/yaml.h>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_io/Projection.h>

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

extern char ** environ;

namespace lockstep_runner
{
namespace
{
using autoware_map_msgs::msg::LaneletMapBin;
using autoware_map_msgs::msg::MapProjectorInfo;

// autoware::map_loader::LocalProjector (lanelet2_local_projector.hpp, not installed).
class LocalProjector : public lanelet::Projector
{
public:
  LocalProjector() : Projector(lanelet::Origin(lanelet::GPSPoint{})) {}
  lanelet::BasicPoint3d forward(const lanelet::GPSPoint & gps) const override
  {
    return lanelet::BasicPoint3d{0.0, 0.0, gps.ele};
  }
  [[nodiscard]] lanelet::GPSPoint reverse(const lanelet::BasicPoint3d & point) const override
  {
    return lanelet::GPSPoint{0.0, 0.0, point.z()};
  }
};

// map_projection_loader's load_map_projector_info (not exported from its library).
MapProjectorInfo load_projector_info(const std::string & yaml_path, const std::string & map_path)
{
  if (std::filesystem::exists(yaml_path)) {
    return autoware::map_projection_loader::load_info_from_yaml(yaml_path);
  }
  if (std::filesystem::exists(map_path)) {
    return autoware::map_projection_loader::load_info_from_lanelet2_map(map_path);
  }
  throw std::runtime_error("no map projector info: neither " + yaml_path + " nor " + map_path);
}

std::string join(const lanelet::ErrorMessages & errors)
{
  std::string out;
  for (const auto & e : errors) out += "\n  " + e;
  return out;
}

// Lanelet2MapLoaderNode::load_map; throws where the node logs and drops the map.
lanelet::LaneletMapPtr load_map(const std::string & path, const MapProjectorInfo & info)
{
  lanelet::ErrorMessages errors{};
  if (info.projector_type != MapProjectorInfo::LOCAL) {
    const auto projector = autoware::geography_utils::get_lanelet2_projector(info);
    auto map = lanelet::load(path, *projector, &errors);
    if (!errors.empty()) throw std::runtime_error("failed to load " + path + ":" + join(errors));
    return map;
  }
  const LocalProjector projector;
  auto map = lanelet::load(path, projector, &errors);
  for (const auto & error : errors) RCLCPP_ERROR_STREAM(rclcpp::get_logger("map_loader"), error);
  for (lanelet::Point3d point : map->pointLayer) {
    if (point.hasAttribute("local_x")) point.x() = point.attribute("local_x").asDouble().value();
    if (point.hasAttribute("local_y")) point.y() = point.attribute("local_y").asDouble().value();
  }
  for (lanelet::Lanelet lanelet : map->laneletLayer) {
    auto left = lanelet.leftBound();
    auto right = lanelet.rightBound();
    std::tie(left, right) = lanelet::geometry::align(left, right);
    lanelet.setLeftBound(left);
    lanelet.setRightBound(right);
  }
  return map;
}

lanelet::Id max_id(const lanelet::LaneletMap & map)
{
  lanelet::Id id = 0;
  const auto scan = [&id](const auto & layer) {
    for (const auto & element : layer) id = std::max(id, element.id());
  };
  scan(map.pointLayer);
  scan(map.lineStringLayer);
  scan(map.polygonLayer);
  scan(map.laneletLayer);
  scan(map.areaLayer);
  for (const auto & element : map.regulatoryElementLayer) id = std::max(id, element->id());
  return id;
}

void write_all(int fd, const void * data, size_t size)
{
  const auto * p = static_cast<const char *>(data);
  while (size > 0) {
    const auto n = ::write(fd, p, size);
    if (n < 0) {
      if (errno == EINTR) continue;
      throw std::runtime_error(std::string("write: ") + std::strerror(errno));
    }
    p += n;
    size -= static_cast<size_t>(n);
  }
}
}  // namespace

MapLoaderConfig read_map_loader_config(
  const std::string & param_yaml_path, const std::string & lanelet2_map_path)
{
  const YAML::Node root = YAML::LoadFile(param_yaml_path);
  YAML::Node params;
  for (const auto & node : root) {  // the one "<node or /**>: ros__parameters:" block
    if (node.second["ros__parameters"]) params = node.second["ros__parameters"];
  }
  if (!params) throw std::runtime_error("no ros__parameters in " + param_yaml_path);
  const auto required = [&](const char * key) {
    if (!params[key]) throw std::runtime_error(std::string("missing ") + key + " in " + param_yaml_path);
    return params[key];
  };
  MapLoaderConfig config;
  config.lanelet2_map_path = lanelet2_map_path;
  config.center_line_resolution = required("center_line_resolution").as<double>();
  config.use_waypoints = required("use_waypoints").as<bool>();
  config.allow_unsupported_version = required("allow_unsupported_version").as<bool>();
  return config;
}

LaneletMapBin make_map_bin(
  const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp, bool allow_used_ids)
{
  const auto & path = config.lanelet2_map_path;
  const auto yaml_path = config.map_projector_info_path.empty()
                           ? (std::filesystem::path(path).parent_path() / "map_projector_info.yaml").string()
                           : config.map_projector_info_path;

  // Takes one id: harmless while the counter stays below the map's ids, which load() registers.
  const lanelet::Id counter_before = lanelet::utils::getId();

  const auto map = load_map(path, load_projector_info(yaml_path, path));
  if (!map) throw std::runtime_error("failed to load " + path);
  if (!allow_used_ids && counter_before > max_id(*map)) {
    throw std::runtime_error(
      "lanelet's id counter (" + std::to_string(counter_before) + ") is past the map's ids (" +
      std::to_string(max_id(*map)) + "): the rebuilt centerlines would not get psim's ids. "
      "Use make_map_bin_in_child.");
  }

  std::string format_version{"null"}, map_version{""};
  lanelet::io_handlers::AutowareOsmParser::parseVersions(path, &format_version, &map_version);
  if (format_version == "null" || format_version.empty() || !isdigit(format_version[0])) {
    if (!config.allow_unsupported_version) {
      throw std::invalid_argument(path + " has no semver-style format_version and allow_unsupported_version is false");
    }
  } else if (const auto major = lanelet::io_handlers::parseMajorVersion(format_version); major.has_value()) {
    if (*major > static_cast<uint64_t>(lanelet::autoware::version) && !config.allow_unsupported_version) {
      throw std::invalid_argument(path + "'s format_version is newer than supported and allow_unsupported_version is false");
    }
  }

  if (config.use_waypoints) {
    lanelet::utils::overwriteLaneletsCenterlineWithWaypoints(map, config.center_line_resolution, false);
  } else {
    lanelet::utils::overwriteLaneletsCenterline(map, config.center_line_resolution, false);
  }

  // create_map_bin_msg (it parses the versions again; same result).
  LaneletMapBin bin = autoware::experimental::lanelet2_utils::to_autoware_map_msgs(map);
  bin.header.stamp = stamp;
  bin.header.frame_id = "map";
  bin.version_map_format = format_version;
  bin.version_map = map_version;
  return bin;
}

LaneletMapBin make_map_bin_in_child(const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp)
{
  const std::string helper =
    ament_index_cpp::get_package_prefix("lockstep_runner") + "/lib/lockstep_runner/lockstep_runner_map_bin";
  std::ostringstream resolution;  // exact: std::to_string(double) keeps 6 digits
  resolution.precision(17);
  resolution << config.center_line_resolution;
  std::vector<std::string> args{
    helper, "--map", config.lanelet2_map_path,
    "--center-line-resolution", resolution.str(),
    "--use-waypoints", config.use_waypoints ? "true" : "false",
    "--allow-unsupported-version", config.allow_unsupported_version ? "true" : "false",
    "--stamp", std::to_string(stamp.sec) + ":" + std::to_string(stamp.nanosec)};
  if (!config.map_projector_info_path.empty()) {
    args.insert(args.end(), {"--projector-info", config.map_projector_info_path});
  }
  std::vector<char *> argv;
  for (auto & a : args) argv.push_back(a.data());
  argv.push_back(nullptr);

  int pipe_fds[2];
  if (::pipe(pipe_fds) != 0) throw std::runtime_error(std::string("pipe: ") + std::strerror(errno));
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addclose(&actions, pipe_fds[0]);
  posix_spawn_file_actions_adddup2(&actions, pipe_fds[1], STDOUT_FILENO);
  posix_spawn_file_actions_addclose(&actions, pipe_fds[1]);
  pid_t pid = 0;
  const int spawned = posix_spawn(&pid, helper.c_str(), &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  ::close(pipe_fds[1]);
  if (spawned != 0) {
    ::close(pipe_fds[0]);
    throw std::runtime_error("posix_spawn " + helper + ": " + std::strerror(spawned));
  }
  std::vector<uint8_t> bytes;
  uint8_t buffer[1 << 16];
  for (;;) {
    const auto n = ::read(pipe_fds[0], buffer, sizeof buffer);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    bytes.insert(bytes.end(), buffer, buffer + n);
  }
  ::close(pipe_fds[0]);
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    throw std::runtime_error(helper + " failed (status " + std::to_string(status) + ")");
  }
  rclcpp::SerializedMessage serialized(bytes.size());
  auto & raw = serialized.get_rcl_serialized_message();
  std::memcpy(raw.buffer, bytes.data(), bytes.size());
  raw.buffer_length = bytes.size();
  LaneletMapBin bin;
  rclcpp::Serialization<LaneletMapBin>().deserialize_message(&serialized, &bin);
  return bin;
}

namespace
{
std::string map_cache_key(const MapLoaderConfig & config)
{
  std::error_code ec;
  const auto map_p = std::filesystem::weakly_canonical(config.lanelet2_map_path, ec);
  const std::string map_str = ec ? config.lanelet2_map_path : map_p.string();
  const auto proj_str = config.map_projector_info_path.empty()
                          ? (std::filesystem::path(map_str).parent_path() / "map_projector_info.yaml").string()
                          : config.map_projector_info_path;
  auto stat_sig = [](const std::string & p) -> std::string {
    std::error_code e;
    if (!std::filesystem::exists(p, e)) return "missing";
    const auto sz = std::filesystem::file_size(p, e);
    const auto mt = std::filesystem::last_write_time(p, e).time_since_epoch().count();
    return std::to_string(sz) + ":" + std::to_string(mt);
  };
  std::ostringstream raw;
  raw.precision(17);
  raw << map_str << '|' << stat_sig(map_str) << '|' << proj_str << '|' << stat_sig(proj_str) << '|'
      << config.center_line_resolution << '|' << (config.use_waypoints ? 1 : 0) << '|'
      << (config.allow_unsupported_version ? 1 : 0);
  std::uint64_t hash = 1469598103934665603ULL;
  for (unsigned char c : raw.str()) {
    hash = (hash ^ c) * 1099511628211ULL;
  }
  std::ostringstream hex;
  hex << std::hex << std::setw(16) << std::setfill('0') << hash;
  return hex.str();
}
}  // namespace

LaneletMapBin make_map_bin_cached(
  const MapLoaderConfig & config, const builtin_interfaces::msg::Time & stamp,
  const std::string & cache_dir)
{
  if (cache_dir.empty()) {
    return make_map_bin_in_child(config, stamp);
  }
  const std::filesystem::path dir(cache_dir);
  const std::filesystem::path cache_file = dir / ("map_" + map_cache_key(config) + ".bin");
  {
    std::ifstream in(cache_file, std::ios::binary | std::ios::ate);
    if (in) {
      const auto sz = static_cast<size_t>(in.tellg());
      if (sz > 0) {
        std::vector<uint8_t> bytes(sz);
        in.seekg(0);
        if (in.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(sz))) {
          rclcpp::SerializedMessage serialized(bytes.size());
          auto & raw = serialized.get_rcl_serialized_message();
          std::memcpy(raw.buffer, bytes.data(), bytes.size());
          raw.buffer_length = bytes.size();
          LaneletMapBin bin;
          rclcpp::Serialization<LaneletMapBin>().deserialize_message(&serialized, &bin);
          bin.header.stamp = stamp;
          return bin;
        }
      }
    }
  }
  auto bin = make_map_bin_in_child(config, stamp);
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (!ec) {
    rclcpp::SerializedMessage serialized;
    rclcpp::Serialization<LaneletMapBin>().serialize_message(&bin, &serialized);
    const auto & raw = serialized.get_rcl_serialized_message();
    const auto tmp = dir / (".map_" + map_cache_key(config) + "." + std::to_string(::getpid()) + ".tmp");
    std::ofstream out(tmp, std::ios::binary);
    if (out && out.write(reinterpret_cast<const char *>(raw.buffer), static_cast<std::streamsize>(raw.buffer_length))) {
      out.close();
      std::filesystem::rename(tmp, cache_file, ec);
      if (ec) std::filesystem::remove(tmp, ec);
    }
  }
  return bin;
}

lanelet::LaneletMapPtr map_from_bin(const LaneletMapBin & bin)
{
  return autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(bin));
}

// Used by lockstep_runner_map_bin: the bin as CDR on a file descriptor.
void write_map_bin(int fd, const LaneletMapBin & bin)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<LaneletMapBin>().serialize_message(&bin, &serialized);
  const auto & raw = serialized.get_rcl_serialized_message();
  write_all(fd, raw.buffer, raw.buffer_length);
}
}  // namespace lockstep_runner
