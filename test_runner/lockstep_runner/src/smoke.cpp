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

#include "param_io.hpp"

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

#include "lockstep_runner/ros_compat.hpp"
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
using lockstep_runner::load_param_map;
using lockstep_runner::make_node;
using lockstep_runner::param_or;
using lockstep_runner::read_planner_params;
using lockstep_runner::read_vehicle_info;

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
    const auto diagnostics = lockstep_runner::compat::make_updater(*node);
    std::shared_ptr<autoware::motion::control::trajectory_follower::LateralControllerBase> lateral =
      std::make_shared<autoware::motion::control::mpc_lateral_controller::MpcLateralController>(
        lockstep_runner::compat::for_control(*node), diagnostics);
    std::shared_ptr<autoware::motion::control::trajectory_follower::LongitudinalControllerBase>
      longitudinal = std::make_shared<
        autoware::motion::control::pid_longitudinal_controller::PidLongitudinalController>(
        lockstep_runner::compat::for_control(*node), diagnostics);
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
