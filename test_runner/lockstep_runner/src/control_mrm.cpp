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

// The MRM side (see control.hpp): the diag graph of autoware_diagnostic_graph_aggregator, the state
// machine of autoware_mrm_handler and autoware_mrm_emergency_stop_operator.

#include "graph/graph.hpp"  // the copy in src/vendor/autoware_diagnostic_graph_aggregator
#include "lockstep_runner/control.hpp"

#include <iterator>
#include <fstream>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <regex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace lockstep_runner
{
namespace
{
namespace agg = autoware::diagnostic_graph_aggregator;
using autoware_adapi_v1_msgs::msg::OperationModeState;

double seconds(Nanoseconds ns) { return static_cast<double>(ns) * 1e-9; }

builtin_interfaces::msg::Time to_stamp(Nanoseconds ns) { return rclcpp::Time(ns, RCL_ROS_TIME); }

// The parameters a file gives a node, parsed by rcl as the node would get them.
std::map<std::string, rclcpp::ParameterValue> read_overrides(const std::string & name, const std::string & file)
{
  const auto node = make_component_node(name, {file}, 0);
  return node->get_node_parameters_interface()->get_parameter_overrides();
}

template <typename T>
T required(
  const std::map<std::string, rclcpp::ParameterValue> & p, const std::string & name,
  const std::string & file)
{
  const auto it = p.find(name);
  if (it == p.end()) {
    throw std::runtime_error("missing parameter " + name + " in " + file);
  }
  return it->second.get<T>();
}

template <typename T>
T optional(
  const std::map<std::string, rclcpp::ParameterValue> & p, const std::string & name, T node_default)
{
  const auto it = p.find(name);
  return it == p.end() ? node_default : it->second.get<T>();
}
}  // namespace

MrmConfig psim_mrm_config(const std::string & autoware_launch_config_dir)
{
  const auto & c = autoware_launch_config_dir;
  MrmConfig config;
  // tier4_system_component.launch.xml: the e2e graph when planning_setting is ml_planner and the
  // system is not redundant.
  config.graph_file = c + "/system/tier4_diagnostics/autoware-main-e2e.yaml";
  config.aggregator_param_file =
    c + "/system/diagnostic_graph_aggregator/diagnostic_graph_aggregator.param.yaml";
  config.converter_param_file = c + "/system/command_mode/converter.param.yaml";
  config.mrm_handler_param_file = c + "/system/mrm_handler/mrm_handler.param.yaml";
  config.emergency_stop_operator_param_file =
    c + "/system/mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml";
  return config;
}

struct MrmChain::Graph
{
  std::unique_ptr<agg::Graph> graph;
  std::vector<std::string> leaves;                     // every diag leaf, by its /diagnostics name
  std::unordered_map<std::string, size_t> node_index;  // node path -> index in the status message
  std::map<std::uint16_t, size_t> mode_to_node;        // command_mode_mappings
  // converter.param.yaml
  std::uint16_t stop{}, autonomous{}, local{}, remote{}, emergency_stop{}, comfortable_stop{}, pull_over{};
  std::set<std::string> reported;
  DiagnosticArray held_ok;  // the leaves not reported, held OK
  bool held_ok_stale{true};
  bool warmed_up{false};
  tier4_system_msgs::msg::DiagGraphStatus status;
};

MrmChain::MrmChain(const MrmConfig & config) : graph_(std::make_unique<Graph>())
{
  auto & g = *graph_;
  // AggregatorNode: graph_vars is empty in psim (system.launch.xml) -- or, in a launcher whose graph asks for it
  // (autoware-main-e2e.yaml: "Requires diagnostic_graph_aggregator graph_vars diag_module_prefix"), the one
  // variable the launcher sets for a level-4 vehicle, diag_module_prefix: "" (level 2 would be "level2/").
  auto variables = std::make_shared<agg::VariablesMap>();
  {
    std::ifstream graph_text(config.graph_file);
    const std::string text((std::istreambuf_iterator<char>(graph_text)), std::istreambuf_iterator<char>());
    if (text.find("diag_module_prefix") != std::string::npos) (*variables)["diag_module_prefix"] = "";
  }
  g.graph = std::make_unique<agg::Graph>(config.graph_file, "lockstep_runner", nullptr, variables);
  const auto structure = g.graph->create_struct_msg(rclcpp::Time(0, 0, RCL_ROS_TIME));
  for (size_t i = 0; i < structure.nodes.size(); ++i) {
    g.node_index[structure.nodes[i].path] = i;
  }
  for (const auto & leaf : structure.diags) {
    g.leaves.push_back(leaf.name);
  }

  // CommandModeMapping
  const auto aggregator = read_overrides("aggregator", config.aggregator_param_file);
  if (!required<bool>(aggregator, "use_command_mode_mappings", config.aggregator_param_file)) {
    throw std::runtime_error("use_command_mode_mappings is false in " + config.aggregator_param_file);
  }
  const std::regex mapping(R"(\{\s*mode:\s*(\d+)\s*,\s*path:\s*([^\s}]+)\s*\})");
  for (const auto & text : required<std::vector<std::string>>(
         aggregator, "command_mode_mappings", config.aggregator_param_file)) {
    std::smatch match;
    if (!std::regex_match(text, match, mapping)) {
      throw std::runtime_error("unreadable command mode mapping " + text);
    }
    const auto it = g.node_index.find(match[2].str());
    if (it == g.node_index.end()) {
      // The node logs "Mode path not found" and leaves the mode out.
      continue;
    }
    g.mode_to_node[static_cast<std::uint16_t>(std::stoul(match[1].str()))] = it->second;
  }

  // ConverterNode
  const auto converter = read_overrides("converter", config.converter_param_file);
  const auto mode_id = [&](const std::string & name) {
    return static_cast<std::uint16_t>(required<std::int64_t>(converter, name, config.converter_param_file));
  };
  g.stop = mode_id("stop");
  g.autonomous = mode_id("autonomous");
  g.local = mode_id("local");
  g.remote = mode_id("remote");
  g.emergency_stop = mode_id("emergency_stop");
  g.comfortable_stop = mode_id("comfortable_stop");
  g.pull_over = mode_id("pull_over");

  // MrmHandler (with the node's defaults for keys the file does not have)
  const auto handler = read_overrides("mrm_handler", config.mrm_handler_param_file);
  use_comfortable_stop_ = optional<bool>(handler, "use_comfortable_stop", false);
  use_pull_over_ = optional<bool>(handler, "use_pull_over", false);
  if (optional<bool>(handler, "use_emergency_holding", false)) {
    throw std::runtime_error("use_emergency_holding is not reproduced (" + config.mrm_handler_param_file + ")");
  }
  mrm_state_.state = MrmState::NORMAL;
  mrm_state_.behavior = MrmState::NONE;

  // MrmEmergencyStopOperator
  const auto stop_operator =
    read_overrides("mrm_emergency_stop_operator", config.emergency_stop_operator_param_file);
  target_acceleration_ =
    required<double>(stop_operator, "target_acceleration", config.emergency_stop_operator_param_file);
  target_jerk_ = required<double>(stop_operator, "target_jerk", config.emergency_stop_operator_param_file);
}

MrmChain::~MrmChain() = default;

void MrmChain::report(Nanoseconds now, const DiagnosticArray & diagnostics)
{
  auto & g = *graph_;
  for (const auto & status : diagnostics.status) {
    if (g.reported.insert(status.name).second) {
      g.held_ok_stale = true;
    }
  }
  // AggregatorNode::on_diag. Arrays more than 1 s old are dropped there.
  g.graph->update(rclcpp::Time(now, RCL_ROS_TIME), diagnostics);
}

void MrmChain::update_graph(Nanoseconds now)
{
  auto & g = *graph_;
  const rclcpp::Time stamp(now, RCL_ROS_TIME);
  if (g.held_ok_stale) {
    g.held_ok.status.clear();
    for (const auto & name : g.leaves) {
      if (g.reported.count(name) == 0) {
        DiagnosticStatus status;
        status.name = name;
        status.level = DiagnosticStatus::OK;
        status.message = "held OK by lockstep_runner (not reproduced)";
        g.held_ok.status.push_back(status);
      }
    }
    g.held_ok_stale = false;
  }
  if (!g.warmed_up) {
    // psim's aggregator runs from the launch, long before the scenario: leaves with a hysteresis
    // (up to 10 s, the lidars in sensing.yaml) have settled to OK by then. Feed the held leaves for
    // the 12 s before the first evaluation at the aggregator's 10 Hz (timeouts are 1 s or more), so
    // that it sees them settled, not STALE.
    constexpr Nanoseconds warm_up = 12'000'000'000LL;
    constexpr Nanoseconds warm_up_step = 100'000'000LL;
    for (Nanoseconds t = now - warm_up; t < now; t += warm_up_step) {
      const rclcpp::Time before(t, RCL_ROS_TIME);
      g.held_ok.header.stamp = before;
      g.graph->update(before, g.held_ok);
      g.graph->update(before);
    }
    g.warmed_up = true;
  }
  g.held_ok.header.stamp = stamp;
  g.graph->update(stamp, g.held_ok);

  // AggregatorNode::on_timer
  g.graph->update(stamp);
  g.status = g.graph->create_status_msg(stamp);

  // CommandModeMapping::update -> ConverterNode::on_availability (modes without a mapping keep
  // their previous value, false at first).
  std::map<std::uint16_t, bool> available;
  for (const auto & [mode, index] : g.mode_to_node) {
    available[mode] = g.status.nodes[index].level == DiagnosticStatus::OK;
  }
  const auto is_available = [&](std::uint16_t mode, bool current) {
    const auto it = available.find(mode);
    return it != available.end() ? it->second : current;
  };
  auto & a = availability_;
  a.stamp = to_stamp(now);
  a.stop = is_available(g.stop, a.stop);
  a.autonomous = is_available(g.autonomous, a.autonomous);
  a.local = is_available(g.local, a.local);
  a.remote = is_available(g.remote, a.remote);
  a.emergency_stop = is_available(g.emergency_stop, a.emergency_stop);
  a.comfortable_stop = is_available(g.comfortable_stop, a.comfortable_stop);
  a.pull_over = is_available(g.pull_over, a.pull_over);
  availability_received_ = true;
}

void MrmChain::update_handler(
  Nanoseconds now, std::uint8_t operation_mode, bool control_mode_autonomous, double velocity)
{
  // MrmHandler::onTimer. isDataReady: the availability has come; the emergency stop operator is
  // always available here. The availability timeout (a delivery monitor) is not reproduced.
  if (!availability_received_) {
    return;
  }
  const auto & a = availability_;
  const bool is_stopped = std::abs(velocity) < 0.001;

  const bool available_current_mode = [&] {
    switch (operation_mode) {
      case OperationModeState::STOP:
        return static_cast<bool>(a.stop);
      case OperationModeState::AUTONOMOUS:
        return static_cast<bool>(a.autonomous);
      case OperationModeState::LOCAL:
        return static_cast<bool>(a.local);
      case OperationModeState::REMOTE:
        return static_cast<bool>(a.remote);
      default:  // UNKNOWN
        return false;
    }
  }();
  const bool is_emergency = !available_current_mode;

  // getCurrentMrmBehavior (without the timeout branches)
  const auto current_behavior = [&]() -> MrmState::_behavior_type {
    const auto b = mrm_state_.behavior;
    if (b == MrmState::NONE || b == MrmState::PULL_OVER) {
      if (a.pull_over && use_pull_over_) return MrmState::PULL_OVER;
      if (a.comfortable_stop && use_comfortable_stop_) return MrmState::COMFORTABLE_STOP;
      return MrmState::EMERGENCY_STOP;
    }
    if (b == MrmState::COMFORTABLE_STOP) {
      if (is_stopped && a.pull_over && use_pull_over_) return MrmState::PULL_OVER;
      if (a.comfortable_stop && use_comfortable_stop_) return MrmState::COMFORTABLE_STOP;
      return MrmState::EMERGENCY_STOP;
    }
    if (b == MrmState::EMERGENCY_STOP) {
      if (is_stopped && a.pull_over && use_pull_over_) return MrmState::PULL_OVER;
      return MrmState::EMERGENCY_STOP;
    }
    return b;
  };

  // updateMrmState
  if (!is_emergency) {
    mrm_state_.state = MrmState::NORMAL;
  } else {
    switch (mrm_state_.state) {
      case MrmState::NORMAL:
        if (control_mode_autonomous) {
          mrm_state_.state = MrmState::MRM_OPERATING;
        }
        break;
      case MrmState::MRM_OPERATING:
        if (is_stopped) {
          if (mrm_state_.behavior != MrmState::PULL_OVER ||
              operation_mode == OperationModeState::STOP /* isArrivedAtGoal */) {
            mrm_state_.state = MrmState::MRM_SUCCEEDED;
          }
        }
        break;
      case MrmState::MRM_SUCCEEDED:
        if (mrm_state_.behavior != current_behavior()) {
          mrm_state_.state = MrmState::MRM_OPERATING;
        }
        break;
      default:  // MRM_FAILED
        break;
    }
  }

  // operateMrm. Requests to the operators succeed at once; only the emergency stop has an operator.
  const auto request = [&](MrmState::_behavior_type behavior, bool operate) {
    if (behavior == MrmState::EMERGENCY_STOP) {
      operator_operating_ = operate;  // MrmEmergencyStopOperator::operateEmergencyStop
    }
  };
  if (mrm_state_.state == MrmState::NORMAL) {
    if (mrm_state_.behavior != MrmState::NONE) {
      request(mrm_state_.behavior, false);
      mrm_state_.behavior = MrmState::NONE;
    }
  } else if (mrm_state_.state == MrmState::MRM_OPERATING) {
    const auto behavior = current_behavior();
    if (behavior != mrm_state_.behavior) {
      request(mrm_state_.behavior, false);
      request(behavior, true);
      mrm_state_.behavior = behavior;
    }
  }
  mrm_state_.stamp = to_stamp(now);
}

void MrmChain::on_gate_output(const Control & gate_output)
{
  // MrmEmergencyStopOperator::onControlCommand
  if (!operator_operating_) {
    operator_prev_ = gate_output;
    operator_prev_received_ = true;
  }
}

Control MrmChain::update_operator(Nanoseconds now)
{
  // MrmEmergencyStopOperator::onTimer
  if (!operator_operating_) {
    return operator_prev_;
  }
  const auto stamp = to_stamp(now);
  Control command;
  if (!operator_prev_received_) {
    command.stamp = command.longitudinal.stamp = command.lateral.stamp = stamp;
    command.longitudinal.velocity = 0.0f;
    command.longitudinal.acceleration = static_cast<float>(target_acceleration_);
    command.longitudinal.jerk = 0.0f;
    command.lateral.steering_tire_angle = 0.0f;
    command.lateral.steering_tire_rotation_rate = 0.0f;
  } else {
    // calcTargetAcceleration: the lateral command stays as it was.
    const auto & prev = operator_prev_;
    command = prev;
    const double dt = seconds(now - rclcpp::Time(prev.stamp).nanoseconds());
    command.stamp = command.longitudinal.stamp = stamp;
    command.longitudinal.velocity = static_cast<float>(
      std::max(prev.longitudinal.velocity + prev.longitudinal.acceleration * dt, 0.0));
    command.longitudinal.acceleration = static_cast<float>(
      std::max(prev.longitudinal.acceleration + target_jerk_ * dt, target_acceleration_));
    command.longitudinal.jerk =
      prev.longitudinal.acceleration == target_acceleration_ ? 0.0f : static_cast<float>(target_jerk_);
  }
  operator_prev_ = command;
  operator_prev_received_ = true;
  return command;
}

bool MrmChain::is_system_emergency() const
{
  // VehicleCmdGate::onMrmState
  const auto s = mrm_state_.state;
  return (s == MrmState::MRM_OPERATING || s == MrmState::MRM_SUCCEEDED || s == MrmState::MRM_FAILED) &&
         mrm_state_.behavior == MrmState::EMERGENCY_STOP;
}

tier4_system_msgs::msg::DiagGraphStruct MrmChain::graph_struct(Nanoseconds now) const
{
  return graph_->graph->create_struct_msg(rclcpp::Time(now, RCL_ROS_TIME));
}

tier4_system_msgs::msg::DiagGraphStatus MrmChain::graph_status(Nanoseconds now) const
{
  return graph_->graph->create_status_msg(rclcpp::Time(now, RCL_ROS_TIME));
}

std::uint8_t MrmChain::node_level(const std::string & path) const
{
  const auto & g = *graph_;
  const auto it = g.node_index.find(path);
  if (it == g.node_index.end()) {
    throw std::runtime_error("no node " + path + " in the diag graph");
  }
  if (g.status.nodes.empty()) {
    return DiagnosticStatus::STALE;  // before the first update_graph
  }
  return g.status.nodes[it->second].level;
}
}  // namespace lockstep_runner
