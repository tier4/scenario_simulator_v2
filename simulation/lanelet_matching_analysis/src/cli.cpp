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
#include <array>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <lanelet_matching_analysis/cli.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

#ifndef LMA_SOURCE_DIR
#define LMA_SOURCE_DIR ""
#endif
#ifndef LMA_BUILD_TYPE
#define LMA_BUILD_TYPE "unknown"
#endif

namespace lanelet_matching_analysis
{
namespace cli
{
Arguments::Arguments(int argc, char * argv[]) : tokens_(argv, argv + argc) {}

auto Arguments::value(const std::string & name, const std::string & fallback) const -> std::string
{
  for (std::size_t i = 1; i + 1 < tokens_.size(); ++i) {
    if (tokens_[i] == name) {
      return tokens_[i + 1];
    }
  }
  return fallback;
}

auto Arguments::has(const std::string & name) const -> bool
{
  return std::find(tokens_.begin() + 1, tokens_.end(), name) != tokens_.end();
}

namespace
{
/// @brief Copy the command line, appending `--ros-args -p <name>:=<value>` unless the caller
///        already set that parameter.
auto withRosParameterOverride(
  int argc, char * argv[], const std::string & name, const std::string & value)
  -> std::vector<std::string>
{
  std::vector<std::string> arguments(argv, argv + argc);

  const auto prefix = name + ":=";
  for (const auto & argument : arguments) {
    if (argument.rfind(prefix, 0) == 0) {
      /// @note The caller set it explicitly; respect that rather than fighting over it.
      return arguments;
    }
  }

  /// @note A second `--ros-args` block is legal, so this composes with a user-supplied one.
  arguments.emplace_back("--ros-args");
  arguments.emplace_back("-p");
  arguments.emplace_back(prefix + value);
  return arguments;
}

auto runCommand(const std::string & command) -> std::string
{
  std::array<char, 256> buffer{};
  std::string output;
  auto * const pipe = popen((command + " 2>/dev/null").c_str(), "r");
  if (pipe == nullptr) {
    return "";
  }
  while (std::fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
    output += buffer.data();
  }
  pclose(pipe);
  while (not output.empty() and (output.back() == '\n' or output.back() == '\r')) {
    output.pop_back();
  }
  return output;
}
}  // namespace

auto initRos(
  int argc, char * argv[], const bool use_custom_centerline,
  const std::optional<std::size_t> domain_id) -> void
{
  auto arguments = withRosParameterOverride(
    argc, argv, "use_custom_centerline", use_custom_centerline ? "true" : "false");
  std::vector<char *> raw;
  raw.reserve(arguments.size());
  for (auto & argument : arguments) {
    raw.push_back(argument.data());
  }
  rclcpp::InitOptions init_options;
  if (domain_id) {
    init_options.set_domain_id(*domain_id);
  }
  rclcpp::init(static_cast<int>(raw.size()), raw.data(), init_options);
}

auto gitDescribe() -> std::pair<std::string, bool>
{
  const std::string source_directory{LMA_SOURCE_DIR};
  if (source_directory.empty()) {
    return {"unknown", false};
  }
  /*
    Read the revision at run time rather than baking it in at configure time: the whole workflow
    is "check out revision A, build, dump; check out revision B, build, dump", and a value frozen
    when CMake last ran would mislabel the second dump.
  */
  const auto sha = runCommand("git -C '" + source_directory + "' rev-parse HEAD");
  if (sha.empty()) {
    return {"unknown", false};
  }
  const auto status = runCommand("git -C '" + source_directory + "' status --porcelain -uno");
  return {sha, not status.empty()};
}

auto architecture() -> std::string
{
#if defined(__x86_64__)
  return "x86_64";
#elif defined(__aarch64__)
  return "aarch64";
#else
  return "unknown";
#endif
}

auto compiler() -> std::string
{
#if defined(__clang__)
  return "Clang " __clang_version__;
#elif defined(__GNUC__)
  return "GNU " + std::to_string(__GNUC__) + "." + std::to_string(__GNUC_MINOR__) + "." +
         std::to_string(__GNUC_PATCHLEVEL__);
#else
  return "unknown";
#endif
}

auto buildType() -> std::string { return LMA_BUILD_TYPE; }

auto timestampUtc() -> std::string
{
  const auto now = std::time(nullptr);
  std::tm utc{};
  gmtime_r(&now, &utc);
  std::ostringstream stream;
  stream << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
  return stream.str();
}

auto zeroPadded(const std::size_t index, const std::size_t count) -> std::string
{
  const auto width = std::to_string(count == 0 ? 0 : count - 1).size();
  auto text = std::to_string(index);
  return std::string(width > text.size() ? width - text.size() : 0, '0') + text;
}

auto shardDomainId(const std::size_t shard_index) -> std::size_t
{
  constexpr std::size_t largest_safe_domain_id = 101;
  return largest_safe_domain_id - shard_index % (largest_safe_domain_id + 1);
}
}  // namespace cli
}  // namespace lanelet_matching_analysis
