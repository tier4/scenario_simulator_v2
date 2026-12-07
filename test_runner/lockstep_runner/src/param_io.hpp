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

// Reading the parameter files the Autoware nodes would be launched with, and the nodes that are
// never spun but hold a component's parameters and a clock the runner sets.

#ifndef LOCKSTEP_RUNNER__PARAM_IO_HPP_
#define LOCKSTEP_RUNNER__PARAM_IO_HPP_

#include <autoware/ml_planner/ml_planner_core.hpp>
#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace lockstep_runner
{
// Every parameter of a YAML file by its (dotted) name, whatever node it is written for.
using ParamMap = std::unordered_map<std::string, rclcpp::Parameter>;

ParamMap load_param_map(const std::string & yaml_path);

template <typename T>
T param_or(const ParamMap & p, const std::string & name, const T & node_default)
{
  const auto it = p.find(name);
  return it == p.end() ? node_default : it->second.get_value<T>();
}

template <typename T>
T required(const ParamMap & p, const std::string & name)
{
  const auto it = p.find(name);
  if (it == p.end()) {
    throw std::runtime_error("missing parameter " + name);
  }
  return it->second.get_value<T>();
}

// $(env X) and $(find-pkg-share P) as the launch files write them.
std::string resolve_substitutions(const std::string & text);

// Mirrors MLPlanner::set_up_params of autoware_ml_planner (ported from mlp_tool's
// planner_setup.hpp, at-team-tools 282880d): a key absent from the YAML takes the node's default.
autoware::ml_planner::MLPlannerParams read_planner_params(const ParamMap & p);

autoware::vehicle_info_utils::VehicleInfo read_vehicle_info(const ParamMap & p);

// A node that is never spun: it holds a component's parameters (the files, in order, as the
// launch hands them) and a clock whose ROS time the runner sets.
// extra_arguments: more ROS arguments after the files (e.g. "-p", "name:=value" for a launch <param>).
// intra_process: the node's publications reach a subscription of this process inside publish().
rclcpp::Node::SharedPtr make_node(
  const std::string & name, const std::vector<std::string> & param_files, std::int64_t now_ns,
  const std::vector<std::string> & extra_arguments = {}, bool intra_process = false);

void set_node_time(rclcpp::Node & node, std::int64_t now_ns);
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__PARAM_IO_HPP_
