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

// Reading a parameter file without a node and without any Autoware component.

#ifndef LOCKSTEP_RUNNER__PARAM_MAP_HPP_
#define LOCKSTEP_RUNNER__PARAM_MAP_HPP_

#include <rcl_yaml_param_parser/parser.h>
#include <rclcpp/rclcpp.hpp>

#include <stdexcept>
#include <string>
#include <unordered_map>

namespace lockstep_runner
{
// Every parameter of a YAML file by its (dotted) name, whatever node it is written for.
using ParamMap = std::unordered_map<std::string, rclcpp::Parameter>;

inline ParamMap load_param_map(const std::string & yaml_path)
{
  rcl_params_t * params = rcl_yaml_node_struct_init(rcl_get_default_allocator());
  if (!rcl_parse_yaml_file(yaml_path.c_str(), params)) {
    rcl_yaml_node_struct_fini(params);
    throw std::runtime_error("failed to parse " + yaml_path);
  }
  const auto map = rclcpp::parameter_map_from(params, "");
  rcl_yaml_node_struct_fini(params);
  ParamMap flat;
  for (const auto & [ns, list] : map) {
    for (const auto & p : list) {
      flat[p.get_name()] = p;
    }
  }
  return flat;
}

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
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__PARAM_MAP_HPP_
