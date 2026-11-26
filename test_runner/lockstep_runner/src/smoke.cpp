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

// The link and initialization gate of the lockstep runner: one executable that holds the headless
// Interpreter and every Autoware component of the critical path, and brings each one up without
// spinning an executor. It does not close the loop. Each stage prints "[stage] OK" or
// "[stage] FAIL: <why>", and the exit code is the number of failed stages.
//
//   lockstep_runner_smoke --osc <scenario.xosc> --out <dir> --config <autoware_launch config dir>
//     --vehicle-info <vehicle_info.param.yaml> --simulator-model <simulator_model.param.yaml>
//     [--model-dir <folder with the ONNX model and metadata.json>] [--steps <n>]
//     [--only <stage>,...] [--accel <ego acceleration command, m/s^2>]
//     [--ros-args ... (global: e.g. -p vehicle_model_type:=DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER)]

#include <autoware/ml_planner/ml_planner_core.hpp>
#include <autoware/mpc_lateral_controller/mpc_lateral_controller.hpp>
#include <autoware/pid_longitudinal_controller/pid_longitudinal_controller.hpp>
#include <autoware/trajectory_follower_base/lateral_controller_base.hpp>
#include <autoware/trajectory_follower_base/longitudinal_controller_base.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_context.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_plugin_base.hpp>
#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils_debug/time_keeper.hpp>
#include <class_loader/class_loader.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <openscenario_interpreter/openscenario_interpreter.hpp>
#include <pluginlib/class_loader.hpp>
#include <rcl_yaml_param_parser/parser.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_for_diffusion_planner.hpp>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <regex>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
using openscenario_interpreter::Interpreter;
using ParamMap = std::unordered_map<std::string, rclcpp::Parameter>;

int failures = 0;
std::string only;  // comma-separated stages to run; a crash (not an exception) ends the process

void stage(const std::string & name, const std::function<std::string()> & body)
{
  if (!only.empty() && ("," + only + ",").find("," + name + ",") == std::string::npos) {
    std::printf("[%s] skipped\n", name.c_str());
    return;
  }
  try {
    const auto note = body();
    std::printf("[%s] OK%s%s\n", name.c_str(), note.empty() ? "" : ": ", note.c_str());
  } catch (const std::exception & error) {
    ++failures;
    std::printf("[%s] FAIL: %s\n", name.c_str(), error.what());
  }
  std::fflush(stdout);
}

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

// Ported from mlp_tool's planner_setup.hpp (at-team-tools 282880d), which mirrors the
// declare_parameter defaults of MLPlanner::set_up_params: a key absent from the YAML takes the
// node's default.
std::string resolve_substitutions(const std::string &text) {
  std::string result = text;
  std::smatch match;
  const std::regex env_re(R"(\$\(env\s+(\w+)\))");
  while (std::regex_search(result, match, env_re)) {
    const char *value = std::getenv(match[1].str().c_str());
    result = match.prefix().str() + (value ? value : "") + match.suffix().str();
  }
  const std::regex pkg_re(R"(\$\(find-pkg-share\s+([\w-]+)\))");
  while (std::regex_search(result, match, pkg_re)) {
    result = match.prefix().str() +
             ament_index_cpp::get_package_share_directory(match[1].str()) +
             match.suffix().str();
  }
  return result;
}

// Mirrors MLPlanner::set_up_params of autoware_ml_planner.
autoware::ml_planner::MLPlannerParams read_planner_params(const ParamMap &p) {
  autoware::ml_planner::MLPlannerParams params;
  params.base_model_directory = resolve_substitutions(
      param_or<std::string>(p, "model.base_model_directory", ""));
  params.onnx_model_filename = param_or<std::string>(
      p, "model.onnx_model_filename", "ml_planner_sampler.onnx");
  params.backend = param_or<std::string>(p, "model.backend", "tensorrt");
  params.trt_precision = param_or<std::string>(p, "model.precision", "fp32");
  params.use_cuda_graph = param_or<bool>(p, "model.use_cuda_graph", true);
  params.plugins_path =
      resolve_substitutions(param_or<std::string>(p, "plugins_path", ""));
  params.build_only = false;
  params.planning_frequency_hz =
      param_or<double>(p, "planning_frequency_hz", 10.0);
  params.traffic_light_group_msg_timeout_seconds =
      param_or<double>(p, "traffic_light_group_msg_timeout_seconds", 0.2);
  params.batch_size = static_cast<int>(param_or<int64_t>(p, "batch_size", 1));
  params.noise_scale_list =
      param_or<std::vector<double>>(p, "noise_scale", {1.0});

  auto &opt = params.trajectory_optimization;
  const std::string o = "trajectory_optimization.";
  opt.enable = param_or<bool>(p, o + "enable", false);
  opt.weight_longitudinal = param_or<double>(p, o + "weight_longitudinal", 0.5);
  opt.weight_lateral = param_or<double>(p, o + "weight_lateral", 0.5);
  opt.weight_yaw = param_or<double>(p, o + "weight_yaw", 0.05);
  opt.weight_velocity = param_or<double>(p, o + "weight_velocity", 0.01);
  opt.weight_steering_angle =
      param_or<double>(p, o + "weight_steering_angle", 1.0);
  opt.weight_acceleration = param_or<double>(p, o + "weight_acceleration", 0.1);
  opt.weight_steering_rate =
      param_or<double>(p, o + "weight_steering_rate", 10.0);
  opt.terminal_weight_scale =
      param_or<double>(p, o + "terminal_weight_scale", 2.5);
  opt.goal.weight_longitudinal =
      param_or<double>(p, o + "goal.weight_longitudinal", 5.0);
  opt.goal.weight_lateral = param_or<double>(p, o + "goal.weight_lateral", 5.0);
  opt.goal.weight_yaw = param_or<double>(p, o + "goal.weight_yaw", 0.5);
  opt.goal.weight_velocity =
      param_or<double>(p, o + "goal.weight_velocity", 0.1);
  opt.goal.snap_distance_m =
      param_or<double>(p, o + "goal.snap_distance_m", 1.0);
  opt.goal.unlatch_horizon_s =
      param_or<double>(p, o + "goal.unlatch_horizon_s", 8.0);
  opt.goal.unlatch_min_speed_mps =
      param_or<double>(p, o + "goal.unlatch_min_speed_mps", 3.0);
  opt.min_velocity_mps = param_or<double>(p, o + "min_velocity_mps", 0.0);
  opt.max_velocity_mps = param_or<double>(p, o + "max_velocity_mps", 30.0);
  opt.min_acceleration_mps2 =
      param_or<double>(p, o + "min_acceleration_mps2", -4.0);
  opt.max_acceleration_mps2 =
      param_or<double>(p, o + "max_acceleration_mps2", 3.0);
  opt.max_steering_rate_rps =
      param_or<double>(p, o + "max_steering_rate_rps", 1.0);
  opt.max_lateral_acceleration_mps2 =
      param_or<double>(p, o + "max_lateral_acceleration_mps2", 3.0);
  opt.max_sqp_iterations =
      static_cast<int>(param_or<int64_t>(p, o + "max_sqp_iterations", 50));
  auto &temporal = opt.temporal_consistency;
  const std::string t = o + "temporal_consistency.";
  temporal.enable = param_or<bool>(p, t + "enable", false);
  temporal.weight_longitudinal =
      param_or<double>(p, t + "weight_longitudinal", 0.4);
  temporal.weight_lateral = param_or<double>(p, t + "weight_lateral", 2.0);
  temporal.weight_yaw = param_or<double>(p, t + "weight_yaw", 0.2);
  temporal.weight_velocity = param_or<double>(p, t + "weight_velocity", 0.4);
  temporal.decay_time_constant_s =
      param_or<double>(p, t + "decay_time_constant_s", 1.0);
  temporal.far_weight_ratio = param_or<double>(p, t + "far_weight_ratio", 0.05);

  auto &avoidance = params.road_border_avoidance;
  const std::string a = "road_border_avoidance.";
  avoidance.enable = param_or<bool>(p, a + "enable", false);
  avoidance.start_time_s = param_or<double>(p, a + "start_time_s", 0.0);
  avoidance.footprint_margin_m =
      param_or<double>(p, a + "footprint_margin_m", 0.2);
  avoidance.search_radius_m = param_or<double>(p, a + "search_radius_m", 120.0);
  avoidance.shift_step_m = param_or<double>(p, a + "shift_step_m", 0.1);
  avoidance.max_lateral_shift_m =
      param_or<double>(p, a + "max_lateral_shift_m", 1.5);
  avoidance.propagate_shift = param_or<bool>(p, a + "propagate_shift", true);

  auto &stop_fixing = params.stop_point_fixing;
  stop_fixing.enable = param_or<bool>(p, "stop_point_fixing.enable", false);
  stop_fixing.velocity_threshold_mps =
      param_or<double>(p, "stop_point_fixing.velocity_threshold_mps", 0.3);
  stop_fixing.min_deceleration_duration_sec = param_or<double>(
      p, "stop_point_fixing.min_deceleration_duration_sec", 1.0);

  params.turn_indicator_hold_duration_sec =
      param_or<double>(p, "turn_indicator_hold_duration_sec", 0.0);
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

// A node that is never spun: it holds a component's parameters and a clock the runner sets.
rclcpp::Node::SharedPtr make_node(
  const std::string & name, const std::vector<std::string> & param_files, int64_t now_ns)
{
  std::vector<std::string> arguments{"--ros-args"};
  for (const auto & file : param_files) {
    if (!std::filesystem::is_regular_file(file)) {
      throw std::runtime_error("no parameter file " + file);
    }
    arguments.push_back("--params-file");
    arguments.push_back(file);
  }
  rclcpp::NodeOptions options;
  options.arguments(arguments);
  auto node = std::make_shared<rclcpp::Node>(name, options);
  auto * clock = node->get_clock()->get_clock_handle();
  if (
    rcl_enable_ros_time_override(clock) != RCL_RET_OK ||
    rcl_set_ros_time_override(clock, now_ns) != RCL_RET_OK) {
    throw std::runtime_error("failed to override the clock of " + name);
  }
  return node;
}

// Hands a message to a node's subscription callback as an executor would, without one.
template <typename Message>
void dispatch(rclcpp::Node & node, const std::string & topic, const Message & message)
{
  rclcpp::SubscriptionBase::SharedPtr found;
  node.get_node_base_interface()->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
    group->find_subscription_ptrs_if([&](const rclcpp::SubscriptionBase::SharedPtr & subscription) {
      if (subscription->get_topic_name() == topic) {
        found = subscription;
      }
      return false;
    });
  });
  if (!found) {
    throw std::runtime_error(std::string(node.get_fully_qualified_name()) + " has no subscription on " + topic);
  }
  std::shared_ptr<void> erased = std::make_shared<Message>(message);
  found->handle_message(erased, rclcpp::MessageInfo{});
}

struct Options
{
  std::string osc, out, config, vehicle_info, simulator_model, model_dir, only;
  int steps = 5;
  double accel = 0.0;
};

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") {
      break;
    }
    if (i + 1 >= argc) {
      throw std::runtime_error("no value for " + arg);
    }
    const std::string value = argv[++i];
    if (arg == "--osc") o.osc = value;
    else if (arg == "--out") o.out = value;
    else if (arg == "--config") o.config = value;
    else if (arg == "--vehicle-info") o.vehicle_info = value;
    else if (arg == "--simulator-model") o.simulator_model = value;
    else if (arg == "--model-dir") o.model_dir = value;
    else if (arg == "--steps") o.steps = std::stoi(value);
    else if (arg == "--only") o.only = value;
    else if (arg == "--accel") o.accel = std::stod(value);
    else throw std::runtime_error("unknown option " + arg);
  }
  if (o.osc.empty() || o.out.empty() || o.config.empty() || o.vehicle_info.empty() ||
      o.simulator_model.empty()) {
    throw std::runtime_error("--osc, --out, --config, --vehicle-info and --simulator-model are required");
  }
  return o;
}
}  // namespace

int main(int argc, char ** argv)
{
  const Options options = parse(argc, argv);
  only = options.only;
  rclcpp::init(argc, argv);  // takes the arguments after --ros-args as global ones
  namespace headless = openscenario_interpreter::headless;
  int64_t now_ns = 0;

  // --- The headless Interpreter, as headless_interpreter_drive_check drives it ---
  std::shared_ptr<Interpreter> interpreter;
  stage("interpreter", [&] {
    rclcpp::NodeOptions node_options;
    node_options.append_parameter_override("osc_path", options.osc);
    node_options.append_parameter_override("local_frame_rate", 30.0);
    node_options.append_parameter_override("local_real_time_factor", 1.0);
    node_options.append_parameter_override("output_directory", options.out);
    node_options.append_parameter_override("headless", true);
    node_options.append_parameter_override("consider_pose_by_road_slope", false);
    interpreter = std::make_shared<Interpreter>(node_options);
    interpreter->configure();
    if (interpreter->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      throw std::runtime_error("configure did not reach inactive");
    }
    interpreter->activate();
    if (interpreter->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      throw std::runtime_error("activate did not reach active");
    }
    return "active, map " + headless::lanelet2MapPath();
  });

  stage("interpreter.step", [&] {
    if (!interpreter) throw std::runtime_error("no interpreter");
    std::string control;
    try {
      headless::setEgoControlCommand("ego", options.accel, 0.0);
      control = "control command mode (accel " + std::to_string(options.accel) + ")";
    } catch (const std::exception & error) {
      control = std::string("trajectory mode (") + error.what() + ")";
    }
    int steps = 0;
    for (; steps < options.steps; ++steps) {
      if (interpreter->step() != Interpreter::StepOutcome::running) {
        throw std::runtime_error(
          "terminated at step " + std::to_string(steps) + ": " + interpreter->resultKind());
      }
    }
    const auto ego = headless::entityState("ego");
    now_ns = static_cast<int64_t>(std::llround(headless::simulationTime() * 1e9));
    std::ostringstream note;
    note << steps << " steps, t=" << headless::simulationTime() << " s, ego (" << ego.pose.position.x
         << ", " << ego.pose.position.y << ") v=" << ego.twist.linear.x << ", "
         << headless::entityStates().size() << " entities, " << control;
    return note.str();
  });

  const auto vehicle_params = load_param_map(options.vehicle_info);
  const auto vehicle_info = read_vehicle_info(vehicle_params);
  const std::string planner_dir = options.config + "/planning/neural_net_planner";

  // --- MLPlannerCore, with acados ---
  stage("ml_planner", [&] {
    auto params = read_planner_params(load_param_map(planner_dir + "/ml_planner.param.yaml"));
    autoware::ml_planner::MLPlannerCore core(params, vehicle_info);
    std::string note = "constructed (optimization " + std::string(params.trajectory_optimization.enable ? "on" : "off") + ")";
    if (interpreter) {
      core.set_map(headless::laneletMap());
      note += ", map set";
    }
    if (!options.model_dir.empty()) {
      params.base_model_directory = options.model_dir;
      for (const auto & entry : std::filesystem::directory_iterator(options.model_dir)) {
        if (entry.path().extension() == ".onnx") params.onnx_model_filename = entry.path().filename();
      }
      core.update_params(params);
      core.load_model();
      note += ", model loaded from " + options.model_dir + "/" + params.onnx_model_filename;
    }
    return note;
  });

  // --- MPC lateral and PID longitudinal controllers, as mlp_tool's TrajectoryFollower ---
  stage("controller", [&] {
    const std::string control = options.config + "/control";
    auto node = make_node(
      "controller", {control + "/common/nearest_search.param.yaml",
                     control + "/trajectory_follower/trajectory_follower_node.param.yaml",
                     control + "/trajectory_follower/longitudinal/pid.param.yaml",
                     control + "/trajectory_follower/lateral/mpc.param.yaml", options.vehicle_info},
      now_ns);
    node->declare_parameter<double>("ctrl_period");
    node->declare_parameter<std::string>("trajectory_reference_mode", "spatial");
    const auto diagnostics = std::make_shared<diagnostic_updater::Updater>(node.get());
    std::shared_ptr<autoware::motion::control::trajectory_follower::LateralControllerBase> lateral =
      std::make_shared<autoware::motion::control::mpc_lateral_controller::MpcLateralController>(
        *node, diagnostics);
    std::shared_ptr<autoware::motion::control::trajectory_follower::LongitudinalControllerBase>
      longitudinal = std::make_shared<
        autoware::motion::control::pid_longitudinal_controller::PidLongitudinalController>(
        *node, diagnostics);
    return std::string("MPC and PID constructed, vehicle_model_type=") +
           node->get_parameter("vehicle_model_type").as_string();
  });

  // --- The trajectory modifier's plugins through pluginlib ---
  stage("trajectory_modifier", [&] {
    namespace modifier = autoware::trajectory_modifier;
    const std::string plugins = planner_dir + "/trajectory_optimizer_plugins";
    const std::string package =
      ament_index_cpp::get_package_share_directory("autoware_trajectory_modifier");
    auto node = make_node(
      "trajectory_modifier",
      {planner_dir + "/trajectory_modifier.param.yaml",
       options.config + "/planning/scenario_planning/common/common.param.yaml",
       options.config +
         "/planning/scenario_planning/lane_driving/motion_planning/path_smoother/"
         "elastic_band_smoother.param.yaml",
       plugins + "/trajectory_point_fixer.param.yaml", plugins + "/trajectory_extender.param.yaml",
       plugins + "/trajectory_spline_smoother.param.yaml",
       plugins + "/trajectory_qp_smoother.param.yaml",
       plugins + "/trajectory_velocity_optimizer.param.yaml",
       plugins + "/trajectory_kinematic_feasibility_enforcer.param.yaml",
       plugins + "/trajectory_mpt_optimizer.param.yaml",
       package + "/config/plugins/trajectory_temporal_mpt_optimizer.param.yaml",
       plugins + "/trajectory_time_sequence_raw_optimizer.param.yaml",
       planner_dir + "/diffusion_planner_vehicle_info.param.yaml", options.simulator_model,
       planner_dir + "/mppi_optimizer.param.yaml"},
      now_ns);
    // Declared before the plugins, so that it outlives them.
    static pluginlib::ClassLoader<modifier::plugin::TrajectoryModifierPluginBase> loader(
      "autoware_trajectory_modifier",
      "autoware::trajectory_modifier::plugin::TrajectoryModifierPluginBase");
    trajectory_modifier_params::ParamListener listener(node->get_node_parameters_interface());
    const auto params = listener.get_params();
    auto context = std::make_shared<modifier::TrajectoryModifierContext>(node.get());
    auto time_keeper = std::make_shared<autoware_utils_debug::TimeKeeper>(
      node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>(
        "~/debug/processing_time_detail_ms", 1));
    std::vector<std::shared_ptr<modifier::plugin::TrajectoryModifierPluginBase>> loaded;
    std::string names;
    for (size_t i = 0; i < params.plugin_names.size(); ++i) {
      const auto & name = params.plugin_names[i];
      if (name.empty()) continue;
      auto plugin = loader.createSharedInstance(name);
      plugin->initialize(name, name + "#" + std::to_string(i), node.get(), time_keeper, context, params);
      names += (names.empty() ? "" : ", ") + plugin->get_short_name();
      loaded.push_back(std::move(plugin));
    }
    return std::to_string(loaded.size()) + " plugins: " + names;
  });

  // --- map_based_prediction, in process: its component factory, and its callbacks called
  //     directly. The output is read back from its publisher through a subscription's take(). ---
  stage("map_based_prediction", [&] {
    const auto [resource, prefix_ignored] = [] {
      std::string content, prefix;
      if (!ament_index_cpp::get_resource("rclcpp_components", "autoware_map_based_prediction", content, &prefix))
        throw std::runtime_error("no rclcpp_components resource");
      return std::make_pair(content, prefix);
    }();
    const auto separator = resource.find(';');
    const std::string class_name = resource.substr(0, separator);
    std::string library = resource.substr(separator + 1);
    library = library.substr(0, library.find('\n'));
    library = ament_index_cpp::get_package_prefix("autoware_map_based_prediction") + "/" + library;
    static class_loader::ClassLoader loader(library);
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<" + class_name + ">");
    rclcpp::NodeOptions node_options;
    node_options.arguments(
      {"--ros-args", "--params-file",
       options.config + "/perception/object_recognition/prediction/map_based_prediction.param.yaml"});
    static auto wrapper = factory->create_node_instance(node_options);
    auto node = std::static_pointer_cast<rclcpp::Node>(wrapper.get_node_instance());
    std::string note = std::string("node ") + node->get_fully_qualified_name() + " created";
    if (!interpreter) return note;

    autoware_map_msgs::msg::LaneletMapBin map_bin;
    lanelet::utils::conversion::toBinMsg(
      std::const_pointer_cast<lanelet::LaneletMap>(headless::laneletMap()), &map_bin);
    map_bin.header.frame_id = "map";
    dispatch(*node, "/vector_map", map_bin);

    auto reader = make_node("prediction_reader", {}, now_ns);
    auto output = reader->create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
      "/map_based_prediction/output/objects", rclcpp::QoS{1}, [](autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr) {});
    autoware_perception_msgs::msg::TrackedObjects objects;
    objects.header.frame_id = "map";
    objects.header.stamp = rclcpp::Time(now_ns);
    dispatch(*node, "/map_based_prediction/input/objects", objects);
    autoware_perception_msgs::msg::PredictedObjects predicted;
    rclcpp::MessageInfo info;
    const bool taken = output->take(predicted, info);
    return note + ", map and objects dispatched, output " +
           (taken ? "read back by take() (" + std::to_string(predicted.objects.size()) + " objects)"
                  : "NOT read back by take()");
  });

  // --- simple_vehicle_models' delay model (SSv2's copy, which the headless ego also uses) ---
  stage("vehicle_model", [&] {
    const auto p = load_param_map(options.simulator_model);
    const std::string ns = "delay_steer_acc_geared_for_diffusion_planner.v" +
                           std::to_string(param_or<int64_t>(p, "delay_steer_acc_geared_for_diffusion_planner.version", 3)) + ".";
    namespace sim = autoware::simulator::simple_planning_simulator;
    std::unique_ptr<SimModelInterface> model =  // SSv2 keeps the base outside the namespace
      std::make_unique<sim::SimModelDelaySteerAccGearedForDiffusionPlanner>(
        param_or<double>(p, "vel_lim", 50.0), param_or<double>(p, "steer_lim", 1.0),
        param_or<double>(p, "vel_rate_lim", 7.0), param_or<double>(p, "steer_rate_lim", 5.0),
        vehicle_info.wheel_base_m, 1.0 / 30.0, param_or<double>(p, ns + "acc_time_delay", 0.1),
        param_or<double>(p, ns + "acc_time_constant", 0.1),
        param_or<double>(p, ns + "steer_time_delay", 0.24),
        param_or<double>(p, ns + "steer_time_constant", 0.27),
        param_or<double>(p, ns + "steer_dead_band", 0.0),
        param_or<double>(p, ns + "steer_bias", 0.0),
        param_or<double>(p, ns + "debug_acc_scaling_factor", 1.0),
        param_or<double>(p, ns + "debug_steer_scaling_factor", 1.0), param_or<double>(p, ns + "k_us", 0.0),
        0.0, false);
    Eigen::VectorXd state = Eigen::VectorXd::Zero(model->getDimX());
    model->setState(state);
    model->setGear(autoware_vehicle_msgs::msg::GearCommand::DRIVE);
    Eigen::VectorXd input(4);
    input << 1.0, autoware_vehicle_msgs::msg::GearCommand::DRIVE, 0.0, 0.0;
    model->setInput(input);
    for (int i = 0; i < 30; ++i) model->update(1.0 / 30.0);
    std::ostringstream note;
    note << "1 s at 1 m/s^2: x=" << model->getX() << " v=" << model->getVx() << " (wheel base "
         << vehicle_info.wheel_base_m << ")";
    return note.str();
  });

  if (interpreter && interpreter->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    interpreter->deactivate();
  }
  // The threads the components started (none should run callbacks: nothing is spun).
  std::string threads;
  int thread_count = 0;
  for (const auto & task : std::filesystem::directory_iterator("/proc/self/task")) {
    std::ifstream comm(task.path() / "comm");
    std::string name;
    std::getline(comm, name);
    threads += (threads.empty() ? "" : ", ") + name;
    ++thread_count;
  }
  std::printf("[threads] %d: %s\n", thread_count, threads.c_str());
  std::printf("RESULT: %d stage(s) failed\n", failures);
  rclcpp::shutdown();
  return failures;
}
