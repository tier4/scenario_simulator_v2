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

#include "param_io.hpp"

#include "lockstep_runner/ros_compat.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_yaml_param_parser/parser.h>

#include <cstdlib>
#include <filesystem>
#include <regex>

namespace lockstep_runner
{
ParamMap load_param_map(const std::string & yaml_path)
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

std::string resolve_substitutions(const std::string & text)
{
  std::string result = text;
  std::smatch match;
  const std::regex env_re(R"(\$\(env\s+(\w+)\))");
  while (std::regex_search(result, match, env_re)) {
    const char * value = std::getenv(match[1].str().c_str());
    result = match.prefix().str() + (value ? value : "") + match.suffix().str();
  }
  const std::regex pkg_re(R"(\$\(find-pkg-share\s+([\w-]+)\))");
  while (std::regex_search(result, match, pkg_re)) {
    result = match.prefix().str() +
             ament_index_cpp::get_package_share_directory(match[1].str()) + match.suffix().str();
  }
  return result;
}

autoware::ml_planner::MLPlannerParams read_planner_params(const ParamMap & p)
{
  autoware::ml_planner::MLPlannerParams params;
  params.base_model_directory =
    resolve_substitutions(param_or<std::string>(p, "model.base_model_directory", ""));
  params.onnx_model_filename =
    param_or<std::string>(p, "model.onnx_model_filename", "ml_planner_sampler.onnx");
  params.backend = param_or<std::string>(p, "model.backend", "tensorrt");
  params.trt_precision = param_or<std::string>(p, "model.precision", "fp32");
  params.use_cuda_graph = param_or<bool>(p, "model.use_cuda_graph", true);
  params.plugins_path = resolve_substitutions(param_or<std::string>(p, "plugins_path", ""));
  params.build_only = false;
  params.planning_frequency_hz = param_or<double>(p, "planning_frequency_hz", 10.0);
  params.traffic_light_group_msg_timeout_seconds =
    param_or<double>(p, "traffic_light_group_msg_timeout_seconds", 0.2);
  params.batch_size = static_cast<int>(param_or<int64_t>(p, "batch_size", 1));
  params.noise_scale_list = param_or<std::vector<double>>(p, "noise_scale", {1.0});
#ifdef LR_ML_PLANNER_LINE_STRING_STEP
  params.line_string_max_step_m = param_or<double>(p, "line_string_max_step_m", 5.0);
#endif

  auto & opt = params.trajectory_optimization;
  const std::string o = "trajectory_optimization.";
  opt.enable = param_or<bool>(p, o + "enable", false);
  opt.weight_longitudinal = param_or<double>(p, o + "weight_longitudinal", 0.5);
  opt.weight_lateral = param_or<double>(p, o + "weight_lateral", 0.5);
  opt.weight_yaw = param_or<double>(p, o + "weight_yaw", 0.05);
  opt.weight_velocity = param_or<double>(p, o + "weight_velocity", 0.01);
  opt.weight_steering_angle = param_or<double>(p, o + "weight_steering_angle", 1.0);
#ifdef LR_ML_PLANNER_JERK
  // The jerk model: acceleration is a state and jerk the input (the node's defaults changed with it).
  opt.weight_acceleration = param_or<double>(p, o + "weight_acceleration", 0.0);
  opt.weight_jerk = param_or<double>(p, o + "weight_jerk", 0.1);
#else
  opt.weight_acceleration = param_or<double>(p, o + "weight_acceleration", 0.1);
#endif
  opt.weight_steering_rate = param_or<double>(p, o + "weight_steering_rate", 10.0);
  opt.terminal_weight_scale = param_or<double>(p, o + "terminal_weight_scale", 2.5);
  opt.goal.weight_longitudinal = param_or<double>(p, o + "goal.weight_longitudinal", 5.0);
  opt.goal.weight_lateral = param_or<double>(p, o + "goal.weight_lateral", 5.0);
  opt.goal.weight_yaw = param_or<double>(p, o + "goal.weight_yaw", 0.5);
  opt.goal.weight_velocity = param_or<double>(p, o + "goal.weight_velocity", 0.1);
  opt.goal.snap_distance_m = param_or<double>(p, o + "goal.snap_distance_m", 1.0);
  opt.goal.unlatch_horizon_s = param_or<double>(p, o + "goal.unlatch_horizon_s", 8.0);
  opt.goal.unlatch_min_speed_mps = param_or<double>(p, o + "goal.unlatch_min_speed_mps", 3.0);
  opt.min_velocity_mps = param_or<double>(p, o + "min_velocity_mps", 0.0);
  opt.max_velocity_mps = param_or<double>(p, o + "max_velocity_mps", 30.0);
  opt.min_acceleration_mps2 = param_or<double>(p, o + "min_acceleration_mps2", -4.0);
  opt.max_acceleration_mps2 = param_or<double>(p, o + "max_acceleration_mps2", 3.0);
#ifdef LR_ML_PLANNER_JERK
  opt.min_jerk_mps3 = param_or<double>(p, o + "min_jerk_mps3", -5.0);
  opt.max_jerk_mps3 = param_or<double>(p, o + "max_jerk_mps3", 5.0);
#endif
  opt.max_steering_rate_rps = param_or<double>(p, o + "max_steering_rate_rps", 1.0);
  opt.max_lateral_acceleration_mps2 =
    param_or<double>(p, o + "max_lateral_acceleration_mps2", 3.0);
  opt.max_sqp_iterations = static_cast<int>(param_or<int64_t>(p, o + "max_sqp_iterations", 50));
  auto & temporal = opt.temporal_consistency;
  const std::string t = o + "temporal_consistency.";
  temporal.enable = param_or<bool>(p, t + "enable", false);
  temporal.weight_longitudinal = param_or<double>(p, t + "weight_longitudinal", 0.4);
  temporal.weight_lateral = param_or<double>(p, t + "weight_lateral", 2.0);
  temporal.weight_yaw = param_or<double>(p, t + "weight_yaw", 0.2);
  temporal.weight_velocity = param_or<double>(p, t + "weight_velocity", 0.4);
  temporal.decay_time_constant_s = param_or<double>(p, t + "decay_time_constant_s", 1.0);
  temporal.far_weight_ratio = param_or<double>(p, t + "far_weight_ratio", 0.05);

  auto & avoidance = params.road_border_avoidance;
  const std::string a = "road_border_avoidance.";
  avoidance.enable = param_or<bool>(p, a + "enable", false);
  avoidance.start_time_s = param_or<double>(p, a + "start_time_s", 0.0);
  avoidance.footprint_margin_m = param_or<double>(p, a + "footprint_margin_m", 0.2);
  avoidance.search_radius_m = param_or<double>(p, a + "search_radius_m", 120.0);
  avoidance.shift_step_m = param_or<double>(p, a + "shift_step_m", 0.1);
  avoidance.max_lateral_shift_m = param_or<double>(p, a + "max_lateral_shift_m", 1.5);
  avoidance.propagate_shift = param_or<bool>(p, a + "propagate_shift", true);

  auto & stop_fixing = params.stop_point_fixing;
  stop_fixing.enable = param_or<bool>(p, "stop_point_fixing.enable", false);
  stop_fixing.velocity_threshold_mps =
    param_or<double>(p, "stop_point_fixing.velocity_threshold_mps", 0.3);
  stop_fixing.min_deceleration_duration_sec =
    param_or<double>(p, "stop_point_fixing.min_deceleration_duration_sec", 1.0);

#ifdef LR_ML_PLANNER_TURN_INDICATOR_HOLD
  params.turn_indicator_hold_duration_sec =
    param_or<double>(p, "turn_indicator_hold_duration_sec", 0.0);
#endif
  return params;
}

autoware::vehicle_info_utils::VehicleInfo read_vehicle_info(const ParamMap & p)
{
  return autoware::vehicle_info_utils::createVehicleInfo(
    required<double>(p, "wheel_radius"), required<double>(p, "wheel_width"),
    required<double>(p, "wheel_base"), required<double>(p, "wheel_tread"),
    required<double>(p, "front_overhang"), required<double>(p, "rear_overhang"),
    required<double>(p, "left_overhang"), required<double>(p, "right_overhang"),
    required<double>(p, "vehicle_height"), required<double>(p, "max_steer_angle"));
}

rclcpp::Node::SharedPtr make_node(
  const std::string & name, const std::vector<std::string> & param_files, std::int64_t now_ns,
  const std::vector<std::string> & extra_arguments, bool intra_process)
{
  std::vector<std::string> arguments{"--ros-args"};
  for (const auto & file : param_files) {
    if (!std::filesystem::is_regular_file(file)) {
      throw std::runtime_error("no parameter file " + file);
    }
    arguments.push_back("--params-file");
    arguments.push_back(file);
  }
  arguments.insert(arguments.end(), extra_arguments.begin(), extra_arguments.end());
  rclcpp::NodeOptions options;
  options.arguments(arguments);
  // The process takes no global ROS arguments (rclcpp::init gets none), so only these files reach
  // the node.
  options.use_global_arguments(false);
  options.use_intra_process_comms(intra_process);
  auto node = compat::make_node(name, options);
  if (rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()) != RCL_RET_OK) {
    throw std::runtime_error("failed to override the clock of " + name);
  }
  set_node_time(*node, now_ns);
  return node;
}

void set_node_time(rclcpp::Node & node, std::int64_t now_ns)
{
  if (rcl_set_ros_time_override(node.get_clock()->get_clock_handle(), now_ns) != RCL_RET_OK) {
    throw std::runtime_error(std::string("failed to set the clock of ") + node.get_name());
  }
}
}  // namespace lockstep_runner
