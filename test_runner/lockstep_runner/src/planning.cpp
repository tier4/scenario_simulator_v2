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

// Copies of the node bodies of autoware_trajectory_modifier (trajectory_modifier.cpp,
// TrajectoryModifier::make_input_data / on_trajectories) and autoware_trajectory_selector
// (trajectory_selector_node.cpp, process_trajectories and its helpers) at universe dce04b89, with the
// polling subscriptions replaced by PlanningInputs and the publishers by return values.

#include "planning.hpp"

#include "param_io.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware/route_handler/route_handler.hpp>
#ifndef LR_SELECTOR_SEPARATE_RANKER
#include <autoware/trajectory_adapter/trajectory_adapter_wrapper.hpp>
#endif
#include <autoware/trajectory_concatenator/trajectory_concatenator_wrapper.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_context.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_data.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_parameters.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_plugin_base.hpp>
#include <autoware/trajectory_modifier/utils.hpp>
#ifndef LR_SELECTOR_SEPARATE_RANKER
#include <autoware/trajectory_ranker/trajectory_ranker_wrapper.hpp>
#endif
#include "lockstep_runner/ros_compat.hpp"

#ifndef LR_SELECTOR_SEPARATE_RANKER
#include <autoware/trajectory_validator/detail/diagnostic.hpp>
#include <autoware/trajectory_validator/detail/risk_action.hpp>
#else
#include <autoware_internal_planning_msgs/msg/scored_candidate_trajectories.hpp>
#endif
#include <autoware/trajectory_validator/trajectory_validator_wrapper.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils_debug/time_keeper.hpp>
#include <autoware_utils_uuid/uuid_helper.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <pluginlib/class_loader.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace lockstep_runner
{
namespace modifier = autoware::trajectory_modifier;
namespace validator = autoware::trajectory_validator;
#ifndef LR_SELECTOR_SEPARATE_RANKER
namespace ranker = autoware::trajectory_ranker;
using autoware_internal_planning_msgs::msg::CandidateTrajectory;
using autoware_internal_planning_msgs::msg::RiskLevel;
using autoware_internal_planning_msgs::msg::ValidationReport;
#else
// simple_trajectory_ranker's parameter file (tier4_planning_component's trajectory_ranker_param_path)
constexpr const char * SIMPLE_RANKER_PARAM_FILE = "simple_trajectory_ranker.param.yaml";
#endif
using diagnostic_msgs::msg::DiagnosticStatus;

std::vector<std::string> modifier_param_files(
  const std::string & config_dir, const std::string & simulator_model)
{
  // In the order trajectory_modifier.launch.xml loads them, with the paths tier4_planning_component
  // and diffusion_planner.launch.xml pass (the temporal MPT one is the package default).
  const std::string planner_dir = config_dir + "/planning/neural_net_planner";
  const std::string plugins = planner_dir + "/trajectory_optimizer_plugins";
  const std::string package = ament_index_cpp::get_package_share_directory("autoware_trajectory_modifier");
  return {
    planner_dir + "/trajectory_modifier.param.yaml",
    config_dir + "/planning/scenario_planning/common/common.param.yaml",
    config_dir + "/planning/scenario_planning/lane_driving/motion_planning/path_smoother/elastic_band_smoother.param.yaml",
    plugins + "/trajectory_point_fixer.param.yaml",
    plugins + "/trajectory_extender.param.yaml",
    plugins + "/trajectory_spline_smoother.param.yaml",
    plugins + "/trajectory_qp_smoother.param.yaml",
    plugins + "/trajectory_velocity_optimizer.param.yaml",
    plugins + "/trajectory_kinematic_feasibility_enforcer.param.yaml",
    plugins + "/trajectory_mpt_optimizer.param.yaml",
    package + "/config/plugins/trajectory_temporal_mpt_optimizer.param.yaml",
    plugins + "/trajectory_time_sequence_raw_optimizer.param.yaml",
    planner_dir + "/diffusion_planner_vehicle_info.param.yaml",
    simulator_model,
    // diffusion_planner.launch.xml passes MPPI's file where the universe has MPPI; elsewhere the modifier's
    // launch default, its package's empty file.
    std::filesystem::is_regular_file(planner_dir + "/mppi_optimizer.param.yaml")
      ? planner_dir + "/mppi_optimizer.param.yaml"
      : package + "/config/empty.param.yaml"};
}

std::optional<double> launcher_external_velocity_limit(const std::string & config_dir)
{
  const std::string launch_file = ament_index_cpp::get_package_share_directory("autoware_launch") +
                                  "/launch/e2e_components/diffusion_planner.launch.xml";
  std::ifstream in(launch_file);
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (
    text.find("autoware_external_velocity_limit_selector") == std::string::npos ||
    text.find("input_external_velocity_limit_mps") == std::string::npos) {
    return std::nullopt;
  }
  // The selector's common_param_path: tier4_planning_component's common_smoother_param_path.
  const auto common = config_dir + "/planning/scenario_planning/common/common.param.yaml";
  return required<double>(load_param_map(common), "max_vel");
}

std::vector<std::string> selector_param_files(
  const std::string & config_dir, const std::string & vehicle_info)
{
  // trajectory_selector.launch.xml's files, plus vehicle_info: the node reads it through
  // VehicleInfoUtils, which psim hands every node as a global parameter file.
  const std::string dir = config_dir + "/planning/neural_net_planner/trajectory_selector";
#ifdef LR_SELECTOR_SEPARATE_RANKER
  // The selector's three files (its validator's diagnostics take the package defaults), and the ranker
  // node's file, which TrajectorySelectorStage hands to the ranker by its name.
  return {
    dir + "/selector.param.yaml", dir + "/concatenator.param.yaml", dir + "/validator.param.yaml", vehicle_info,
    config_dir + "/planning/neural_net_planner/" + SIMPLE_RANKER_PARAM_FILE};
#else
  return {
    dir + "/selector.param.yaml", dir + "/concatenator.param.yaml", dir + "/validator.param.yaml",
    dir + "/ranker.param.yaml", dir + "/validator_diagnostic.param.yaml", vehicle_info};
#endif
}

autoware_map_msgs::msg::LaneletMapBin make_headless_map_bin()
{
  autoware_map_msgs::msg::LaneletMapBin bin;
  lanelet::utils::conversion::toBinMsg(
    std::const_pointer_cast<lanelet::LaneletMap>(openscenario_interpreter::headless::laneletMap()), &bin);
  bin.header.frame_id = "map";
  return bin;
}

// --- trajectory_modifier ------------------------------------------------------------------------

struct TrajectoryModifierStage::Impl
{
  // Declared in this order so that the plugins go first, then the loader, then the node.
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<trajectory_modifier_params::ParamListener> param_listener;
  modifier::TrajectoryModifierParams params;
  pluginlib::ClassLoader<modifier::plugin::TrajectoryModifierPluginBase> plugin_loader{
    "autoware_trajectory_modifier", "autoware::trajectory_modifier::plugin::TrajectoryModifierPluginBase"};
  std::shared_ptr<modifier::TrajectoryModifierContext> context;
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper;
  std::vector<std::shared_ptr<modifier::plugin::TrajectoryModifierPluginBase>> plugins;
  autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr lanelet_map_bin;
  std::shared_ptr<lanelet::LaneletMap> lanelet_map;
};

TrajectoryModifierStage::TrajectoryModifierStage(
  const std::vector<std::string> & param_files, const autoware_map_msgs::msg::LaneletMapBin & map_bin,
  std::int64_t now_ns, const std::vector<std::string> & extra_arguments)
: impl_(std::make_unique<Impl>())
{
  auto & m = *impl_;
  std::vector<std::string> arguments{"-r", "__ns:=/planning/trajectory_generator"};
  arguments.insert(arguments.end(), extra_arguments.begin(), extra_arguments.end());
  // The node's name and namespace as the launch gives them (its "~/" topics resolve under it).
  m.node = make_node("trajectory_modifier", param_files, now_ns, arguments);
  m.param_listener = std::make_unique<trajectory_modifier_params::ParamListener>(m.node->get_node_parameters_interface());
  m.params = m.param_listener->get_params();
  m.context = std::make_shared<modifier::TrajectoryModifierContext>(m.node.get());
  m.time_keeper = std::make_shared<autoware_utils_debug::TimeKeeper>(
    m.node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>("~/debug/processing_time_detail_ms", 1));
  // load_plugins / load_plugin. The node logs and skips a plugin that fails to load; here that is an
  // error, since the run would silently differ from psim.
  for (std::size_t index = 0; index < m.params.plugin_names.size(); ++index) {
    const auto & class_name = m.params.plugin_names.at(index);
    if (class_name.empty()) continue;
    auto plugin = m.plugin_loader.createSharedInstance(class_name);
    plugin->initialize(class_name, class_name + "#" + std::to_string(index), m.node.get(), m.time_keeper, m.context, m.params);
    m.plugins.push_back(std::move(plugin));
  }
  // on_map
  m.lanelet_map_bin = std::make_shared<const autoware_map_msgs::msg::LaneletMapBin>(map_bin);
  m.lanelet_map = autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(map_bin));
}

TrajectoryModifierStage::~TrajectoryModifierStage() = default;

rclcpp::Node::SharedPtr TrajectoryModifierStage::node() const { return impl_->node; }

std::vector<std::string> TrajectoryModifierStage::plugin_names() const
{
  std::vector<std::string> names;
  for (const auto & plugin : impl_->plugins) names.push_back(plugin->get_short_name());
  return names;
}

TrajectoryModifierStage::Result TrajectoryModifierStage::process(
  const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns)
{
  auto & m = *impl_;
  set_node_time(*m.node, now_ns);
  Result result;
  // update_params, as on_trajectories calls it (the listener reports old params on the first call,
  // since the plugins declare theirs after the listener took its snapshot).
  if (m.param_listener->is_old(m.params)) {
    auto updated = m.param_listener->get_params();
    if (updated.plugin_names != m.params.plugin_names) {
      throw std::runtime_error("the trajectory modifier's plugin_names changed during the run");
    }
    m.params = std::move(updated);
    for (auto & plugin : m.plugins) plugin->update_params(m.params);
    ++result.parameter_updates;
  }

  // make_input_data
  modifier::TrajectoryModifierData data;
  m.context->refresh_external_velocity_limit();
  data.has_external_velocity_limit_snapshot = true;
  data.external_velocity_limit = m.context->external_velocity_limit.active_limit();
  data.external_velocity_limit_clear_revision = m.context->external_velocity_limit.clear_revision();
  m.context->refresh_scenario_max_velocity();
  data.has_scenario_max_velocity_snapshot = true;
  data.scenario_max_velocity = m.context->scenario_max_velocity();
  data.current_odometry = inputs.odometry;
  data.current_acceleration = inputs.acceleration;
  data.current_steering = inputs.steering;
  data.predicted_objects = inputs.predicted_objects;
  data.tracked_objects = inputs.tracked_objects;
  data.obstacle_pointcloud = nullptr;  // psim has no /perception/obstacle_segmentation/pointcloud
  data.route = inputs.route;
  data.traffic_light_signals = inputs.traffic_signals;
  data.lanelet_map = m.lanelet_map;
  data.lanelet_map_bin = compat::const_message<autoware_map_msgs::msg::LaneletMapBin>(m.lanelet_map_bin);
  if (!data.current_odometry || !data.current_acceleration) {
    result.skipped = "Data is not ready: odometry or acceleration is not set";
    return result;
  }

  // on_trajectories
  result.output = candidates;
  for (std::size_t candidate_index = 0; candidate_index < result.output.candidate_trajectories.size();
       ++candidate_index) {
    auto & candidate = result.output.candidate_trajectories.at(candidate_index);
    auto candidate_data = data;
    candidate_data.candidate_header = candidate.header;
    candidate_data.candidate_index = candidate_index;
    candidate_data.candidate_count = result.output.candidate_trajectories.size();
    for (auto & plugin : m.plugins) {
      const auto processed = plugin->process(candidate.points, candidate_data);
      plugin->publish_debug_data("trajectory_" + std::to_string(candidate_index));
      plugin->publish_planning_factor();
      if (processed == modifier::plugin::ProcessingResult::Modified) {
        result.modified.push_back(plugin->get_short_name());
      }
    }
    if (candidate.points.size() < 3) {
      candidate.points = modifier::utils::generate_three_point_stopped_trajectory(
        candidate.points, *candidate_data.current_odometry);
    }
  }
  result.published = true;
  return result;
}

// --- trajectory_selector ------------------------------------------------------------------------

std::vector<std::string> SelectorVerdict::errors() const
{
  std::vector<std::string> names;
  for (const auto & [name, level] : statuses) {
    if (level >= DiagnosticStatus::ERROR) names.push_back(name);
  }
  return names;
}

diagnostic_msgs::msg::DiagnosticArray SelectorVerdict::diagnostics(const builtin_interfaces::msg::Time & stamp) const
{
  // BasicDiagnosticsInterface: name "<node>: <status>", hardware_id the node's name, message "OK" at
  // OK and "<status> triggered" otherwise. The node publishes one array per status; one array here.
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = stamp;
  for (const auto & [name, level] : statuses) {
    DiagnosticStatus status;
    status.level = level;
    status.name = node_name + ": " + name;
    status.hardware_id = node_name;
    status.message = level == DiagnosticStatus::OK ? "OK" : name + " triggered";
    array.status.push_back(status);
  }
  return array;
}

#ifndef LR_SELECTOR_SEPARATE_RANKER
namespace
{
std::optional<ranker::TrajectorySource> generator_name_prefix_to_source(const std::string & prefix)
{
  static const std::unordered_map<std::string, ranker::TrajectorySource> table = {
    {"DiffusionPlanner_", ranker::TrajectorySource::DIFFUSION_PLANNER},
    {"MLPlanner_", ranker::TrajectorySource::DIFFUSION_PLANNER},
    {"MinimumRuleBasedPlanner_Go", ranker::TrajectorySource::BACKUP_PLANNER_GO},
    {"MinimumRuleBasedPlanner_Stop", ranker::TrajectorySource::BACKUP_PLANNER_STOP},
    {"SafetyPlanner_Normal", ranker::TrajectorySource::BACKUP_PLANNER_GO},
    {"SafetyPlanner_Cautious", ranker::TrajectorySource::BACKUP_PLANNER_STOP},
  };
  const auto it = table.find(prefix);
  if (it == table.end()) return std::nullopt;
  return it->second;
}

RiskLevel::_level_type get_trajectory_risk_level(
  const CandidateTrajectory & trajectory, const std::vector<ValidationReport> & reports)
{
  const auto it = std::find_if(reports.begin(), reports.end(), [&](const auto & report) {
    return trajectory.generator_id == report.generator_id;
  });
  return it == reports.end() ? RiskLevel::FATAL : it->risk.level;
}
}  // namespace

struct TrajectorySelectorStage::Impl
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper;
  std::unique_ptr<autoware::trajectory_concatenator::TrajectoryConcatenatorWrapper> concatenator;
  std::unique_ptr<validator::TrajectoryValidatorWrapper> validator;
  std::unique_ptr<ranker::TrajectoryRankerWrapper> ranker;
  std::unique_ptr<autoware::trajectory_adapter::TrajectoryAdapterWrapper> adapter;
  std::shared_ptr<lanelet::LaneletMap> lanelet_map;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route;
  std::shared_ptr<autoware::route_handler::RouteHandler> route_handler;
  std::vector<std::string> generator_name_prefixes;
  std::int64_t fallback_period_ns{0};
  // trigger_mode_: MAIN at start and on each generative message, BACKUP once the fallback timer fires.
  SelectorVerdict::Trigger trigger_mode{SelectorVerdict::Trigger::MAIN};
  // TrajectoryValidatorDiagnostic's configuration: filter -> (action -> status name), and every
  // status it tracks.
  validator::FilterConfiguredActionsMap configured_actions;
  std::string no_candidates_status;
  std::vector<std::string> tracked_statuses;

  ranker::RankerInputTrajectories to_ranker_input_trajectories(
    const CandidateTrajectories & trajectories, const std::vector<ValidationReport> & reports) const;
  std::map<std::string, std::int8_t> diagnose(
    const std::vector<ValidationReport> & reports,
    const std::unordered_set<std::string> & active_filter_names) const;
  std::vector<std::string> rejected_candidates(
    const CandidateTrajectories & concatenated, const CandidateTrajectories & valid,
    const std::vector<ValidationReport> & reports,
    const std::unordered_set<std::string> & active_filter_names) const;
  SelectorVerdict process_trajectories(const PlanningInputs & inputs, SelectorVerdict::Trigger trigger);
};

TrajectorySelectorStage::TrajectorySelectorStage(
  const std::vector<std::string> & param_files, const autoware_map_msgs::msg::LaneletMapBin & map_bin,
  const autoware_planning_msgs::msg::LaneletRoute & route, std::int64_t now_ns)
: impl_(std::make_unique<Impl>())
{
  auto & s = *impl_;
  s.node = make_node(
    "trajectory_selector_node", param_files, now_ns,
    {"-r", "__ns:=/planning/trajectory_selector", "-p", "pseudo_emergency_stop.enable:=false"});
  s.time_keeper = std::make_shared<autoware_utils_debug::TimeKeeper>(
    s.node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>(
      "~/debug/processing_time_detail_ms/trajectory_selector", 1));
  s.route_handler = std::make_shared<autoware::route_handler::RouteHandler>();
  const auto vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(*s.node).getVehicleInfo();
  s.concatenator = std::make_unique<autoware::trajectory_concatenator::TrajectoryConcatenatorWrapper>(
    compat::for_planning(*s.node), s.node->get_node_parameters_interface());
  s.validator = std::make_unique<validator::TrajectoryValidatorWrapper>(
    compat::for_planning(*s.node), s.node->get_node_parameters_interface(), vehicle_info, s.time_keeper);
  s.ranker = std::make_unique<ranker::TrajectoryRankerWrapper>(
    compat::for_planning(*s.node), s.node->get_node_parameters_interface(), vehicle_info, s.time_keeper);
  s.adapter = std::make_unique<autoware::trajectory_adapter::TrajectoryAdapterWrapper>(
    compat::for_planning(*s.node), s.time_keeper);
  // selector::Params (generator_name_prefixes, fallback_period_ms), read as the node's listener reads them.
  s.generator_name_prefixes = s.node->declare_parameter<std::vector<std::string>>("generator_name_prefixes");
  s.fallback_period_ns = s.node->declare_parameter<std::int64_t>("fallback_period_ms") * 1'000'000;
  // TrajectoryValidatorWrapper::init_diagnostic declared these.
  s.configured_actions = validator::make_filter_configured_actions_map(
    s.node->get_parameter("configured_actions").as_string_array());
  s.no_candidates_status = s.node->get_parameter("no_candidates_diag_status_name").as_string();
  std::set<std::string> statuses;  // build_diagnostic_interface_map
  for (const auto & [filter, actions] : s.configured_actions) {
    for (const auto & [action, status] : actions) {
      if (!status.empty()) statuses.insert(status);
    }
  }
  if (!s.no_candidates_status.empty()) statuses.insert(s.no_candidates_status);
  s.tracked_statuses.assign(statuses.begin(), statuses.end());
  // map_callback / route_callback (both transient local: there before the first cycle)
  s.lanelet_map = autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(map_bin));
  s.route_handler->setMap(map_bin);
  s.route = std::make_shared<const autoware_planning_msgs::msg::LaneletRoute>(route);
  s.route_handler->setRoute(route);
}

TrajectorySelectorStage::~TrajectorySelectorStage() = default;

std::int64_t TrajectorySelectorStage::fallback_period_ns() const { return impl_->fallback_period_ns; }

SelectorVerdict TrajectorySelectorStage::on_generative(
  const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
  impl_->concatenator->add_candidate(candidates);
  impl_->trigger_mode = SelectorVerdict::Trigger::MAIN;
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::MAIN);
}

SelectorVerdict TrajectorySelectorStage::on_fallback(const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
  impl_->trigger_mode = SelectorVerdict::Trigger::BACKUP;
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::BACKUP);
}

std::optional<SelectorVerdict> TrajectorySelectorStage::on_backup(
  const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
  impl_->concatenator->add_candidate(candidates);
  if (impl_->trigger_mode != SelectorVerdict::Trigger::BACKUP) return std::nullopt;
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::BACKUP);
}

ranker::RankerInputTrajectories TrajectorySelectorStage::Impl::to_ranker_input_trajectories(
  const CandidateTrajectories & trajectories, const std::vector<ValidationReport> & reports) const
{
  std::unordered_map<std::string, std::string> uuid_to_name;
  for (const auto & info : trajectories.generator_info) {
    uuid_to_name[autoware_utils_uuid::to_hex_string(info.generator_id)] = info.generator_name.data;
  }
  const auto get_source = [&](const std::string & name) -> std::optional<ranker::TrajectorySource> {
    for (const auto & prefix : generator_name_prefixes) {
      if (name.rfind(prefix, 0) == 0) return generator_name_prefix_to_source(prefix);
    }
    return std::nullopt;
  };
  ranker::RankerInputTrajectories input;
  for (const auto & candidate : trajectories.candidate_trajectories) {
    const auto risk_level = get_trajectory_risk_level(candidate, reports);
    const auto name = uuid_to_name.find(autoware_utils_uuid::to_hex_string(candidate.generator_id));
    if (name == uuid_to_name.end()) continue;
    const auto source = get_source(name->second);
    if (!source) continue;
    input.push_back(ranker::RankerInputTrajectory{candidate, risk_level, source.value()});
  }
  return input;
}

std::map<std::string, std::int8_t> TrajectorySelectorStage::Impl::diagnose(
  const std::vector<ValidationReport> & reports,
  const std::unordered_set<std::string> & active_filter_names) const
{
  // TrajectoryValidatorDiagnostic::update_and_publish without the publishing. Metrics of shadow-mode
  // filters (not in active_filter_names) do not count, so their statuses stay OK.
  std::map<std::string, std::int8_t> levels;
  for (const auto & name : tracked_statuses) levels[name] = DiagnosticStatus::OK;
  if (reports.empty()) {
    if (!no_candidates_status.empty()) levels[no_candidates_status] = DiagnosticStatus::ERROR;
    return levels;
  }
  std::unordered_map<std::string, validator::Action> filter_current_action;
  for (const auto & report : reports) {
    std::unordered_map<std::string, validator::Action> candidate_action;
    for (const auto & metric : report.metrics) {
      if (active_filter_names.empty() || !active_filter_names.count(metric.validator_name)) continue;
      const auto action = validator::convert_risk_level_to_action(metric.risk.level);
      auto [entry, inserted] = candidate_action.emplace(metric.validator_name, action);
      if (!inserted) entry->second = std::max(entry->second, action);
    }
    for (const auto & [name, action] : candidate_action) {
      auto [entry, inserted] = filter_current_action.emplace(name, action);
      if (!inserted) entry->second = std::min(entry->second, action);
    }
  }
  for (const auto & [filter, action] : filter_current_action) {
    if (action == validator::Action::NONE) continue;
    const auto it = configured_actions.find(filter);
    if (it == configured_actions.end()) continue;
    for (const auto & [configured, status] : it->second) {
      if (!status.empty() && configured != validator::Action::NONE && action == configured) {
        levels[status] = validator::map_action_to_diagnostic_level(configured);
      }
    }
  }
  return levels;
}

std::vector<std::string> TrajectorySelectorStage::Impl::rejected_candidates(
  const CandidateTrajectories & concatenated, const CandidateTrajectories & valid,
  const std::vector<ValidationReport> & reports,
  const std::unordered_set<std::string> & active_filter_names) const
{
  // Not part of the node: which candidates the validator removed and what its active filters said
  // about them, named as the diagnostics name them, so a cycle the safety planner won can be traced
  // to the filters that removed the ML planner's trajectory.
  std::unordered_map<std::string, std::string> uuid_to_name;
  for (const auto & info : concatenated.generator_info) {
    uuid_to_name[autoware_utils_uuid::to_hex_string(info.generator_id)] = info.generator_name.data;
  }
  std::unordered_set<std::string> kept;
  for (const auto & candidate : valid.candidate_trajectories) {
    kept.insert(autoware_utils_uuid::to_hex_string(candidate.generator_id));
  }
  std::vector<std::string> rejected;
  for (const auto & report : reports) {
    const auto id = autoware_utils_uuid::to_hex_string(report.generator_id);
    if (kept.count(id)) continue;
    const auto name = uuid_to_name.find(id);
    std::string entry = (name == uuid_to_name.end() ? id : name->second) + ":";
    std::set<std::string> statuses;
    for (const auto & metric : report.metrics) {
      if (!active_filter_names.empty() && !active_filter_names.count(metric.validator_name)) continue;
      const auto action = validator::convert_risk_level_to_action(metric.risk.level);
      if (action == validator::Action::NONE) continue;
      std::string status = metric.validator_name;
      const auto it = configured_actions.find(metric.validator_name);
      if (it != configured_actions.end()) {
        for (const auto & [configured, configured_status] : it->second) {
          if (configured == action && !configured_status.empty()) status = configured_status;
        }
      }
      statuses.insert(status);
    }
    std::string listed;
    for (const auto & status : statuses) listed += (listed.empty() ? "" : "|") + status;
    rejected.push_back(entry + (listed.empty() ? "-" : listed));
  }
  return rejected;
}

SelectorVerdict TrajectorySelectorStage::Impl::process_trajectories(
  const PlanningInputs & inputs, SelectorVerdict::Trigger trigger)
{
  SelectorVerdict verdict;
  verdict.trigger = trigger;
  verdict.node_name = node->get_name();
  const auto concatenated = concatenator->get_concatenated();
  verdict.candidates = concatenated.candidate_trajectories.size();
  if (concatenated.candidate_trajectories.empty()) {
    verdict.skipped = "No concatenated trajectories received yet";
    return verdict;
  }

  // take_validator_data
  validator::FilterContext context;
  context.odometry = inputs.odometry;
  context.predicted_objects = inputs.predicted_objects;
  context.acceleration = inputs.acceleration;
  context.traffic_light_signals = inputs.traffic_signals
                                    ? inputs.traffic_signals
                                    : std::make_shared<const autoware_perception_msgs::msg::TrafficLightGroupArray>();
  context.route = route;
  context.segmented_pointcloud = nullptr;
  context.lanelet_map = lanelet_map;
  if (!context.odometry) {
    verdict.skipped = "Failed to take odometry data";
    return verdict;
  }
  if (!context.predicted_objects) {
    verdict.skipped = "Failed to take predicted objects data";
    return verdict;
  }
  if (!context.acceleration) {
    verdict.skipped = "Failed to take acceleration data";
    return verdict;
  }
  if (!context.lanelet_map || context.lanelet_map->laneletLayer.empty()) {
    verdict.skipped = "Lanelet map is not available";
    return verdict;
  }

  const auto report = validator->validate_trajectories(concatenated, context);
  verdict.validated = true;
  verdict.valid = report.valid_trajectories.candidate_trajectories.size();
  std::unordered_set<std::string> active_filter_names;
  for (const auto & table : report.evaluation_tables) {
    for (const auto & evaluation : table.plugin_evaluations) {
      if (!evaluation.is_shadow_mode) active_filter_names.insert(evaluation.plugin_name);
    }
  }
  verdict.statuses = diagnose(report.validation_reports, active_filter_names);
  verdict.rejected = rejected_candidates(concatenated, report.valid_trajectories, report.validation_reports, active_filter_names);

  const auto input_trajectories = to_ranker_input_trajectories(report.valid_trajectories, report.validation_reports);
  ranker::RankerContext ranker_context;
  ranker_context.route_handler = route_handler;
  ranker_context.odometry = inputs.odometry;
  ranker_context.generator_info = report.valid_trajectories.generator_info;
  const auto scored = ranker->rank_trajectories(input_trajectories, ranker_context);
  const auto adapted = adapter->get_trajectory(scored);
  if (!adapted) return verdict;
  verdict.trajectory = adapted->trajectory;
#ifdef LR_ADAPTER_BEST_GENERATOR
  verdict.best_generator = adapted->best_generator_name;
  verdict.best_score = adapted->best_score;
#endif
  verdict.turn_indicators = adapted->turn_indicators;
  verdict.turn_indicators->stamp = node->now();
  return verdict;
}
#else  // LR_SELECTOR_SEPARATE_RANKER
// The selector of a universe whose trajectory_selector node only concatenates and validates
// (trajectory_selector_node.cpp: on_anchor_trajectories / concatenate_and_validate): its validator wrapper
// returns the candidates as they came and publishes its diagnostics itself. The node's output goes to two
// nodes of their own, simple_trajectory_ranker (trajectories_callback) and trajectory_adapter_node (process),
// each a subscription callback that publishes at once: they are called here in the same tick, as copies.
// diffusion_planner.launch.xml of that universe leaves the adapter's turn indicators on its private topic
// (the planner publishes /planning/turn_indicators_cmd), so the verdict carries none.

struct TrajectorySelectorStage::Impl
{
  rclcpp::Node::SharedPtr node;         // trajectory_selector_node (intra-process, for the diagnostics tap)
  rclcpp::Node::SharedPtr ranker_node;  // trajectory_ranker_node: holds simple_trajectory_ranker's parameters
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper;
  std::unique_ptr<autoware::trajectory_concatenator::TrajectoryConcatenatorWrapper> concatenator;
  std::unique_ptr<validator::TrajectoryValidatorWrapper> validator;
  // What the validator's DiagnosticsInterfaces publish on /diagnostics, taken intra-process inside the call.
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_tap;
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> tapped;
  std::shared_ptr<lanelet::LaneletMap> lanelet_map;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route;
  std::vector<std::string> ranked_generator_name_prefixes;
  std::int64_t fallback_period_ns{0};

  std::map<std::string, std::int8_t> take_statuses();
  autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories rank(const CandidateTrajectories & msg) const;
  SelectorVerdict process_trajectories(const PlanningInputs & inputs, SelectorVerdict::Trigger trigger);
};

TrajectorySelectorStage::TrajectorySelectorStage(
  const std::vector<std::string> & param_files, const autoware_map_msgs::msg::LaneletMapBin & map_bin,
  const autoware_planning_msgs::msg::LaneletRoute & route, std::int64_t now_ns)
: impl_(std::make_unique<Impl>())
{
  auto & s = *impl_;
  // selector_param_files puts simple_trajectory_ranker's file among the selector's: it goes to the ranker.
  std::vector<std::string> selector_files, ranker_files;
  for (const auto & file : param_files) {
    (std::filesystem::path(file).filename() == SIMPLE_RANKER_PARAM_FILE ? ranker_files : selector_files).push_back(file);
  }
  s.node = make_node(
    "trajectory_selector_node", selector_files, now_ns,
    {"-r", "__ns:=/planning/trajectory_selector", "-p", "pseudo_emergency_stop.enable:=false"},
    /*intra_process=*/true);
  s.ranker_node = make_node("trajectory_ranker_node", ranker_files, now_ns, {"-r", "__ns:=/planning/trajectory_selector"});
  s.time_keeper = std::make_shared<autoware_utils_debug::TimeKeeper>(
    s.node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>(
      "~/debug/processing_time_detail_ms/trajectory_selector", 1));
  // The tap before the wrapper: the DiagnosticsInterfaces it builds publish on /diagnostics (QoS 10).
  s.diagnostics_tap = s.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(100), [&s](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr array) {
      s.tapped.insert(s.tapped.end(), array->status.begin(), array->status.end());
    });
  const auto vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(*s.node).getVehicleInfo();
  s.concatenator = std::make_unique<autoware::trajectory_concatenator::TrajectoryConcatenatorWrapper>(
    compat::for_planning(*s.node), s.node->get_node_parameters_interface());
  s.validator = std::make_unique<validator::TrajectoryValidatorWrapper>(
    compat::for_planning(*s.node), s.node->get_node_parameters_interface(), vehicle_info, s.time_keeper);
  // selector::Params (fallback_period_ms); SimpleTrajectoryRanker's get_or_declare_parameter.
  s.fallback_period_ns = s.node->declare_parameter<std::int64_t>("fallback_period_ms") * 1'000'000;
  s.ranked_generator_name_prefixes =
    s.ranker_node->declare_parameter<std::vector<std::string>>("ranked_generator_name_prefixes");
  // map_callback; the route is the polling subscriber's latest (transient local: there from the first cycle)
  s.lanelet_map = autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(map_bin));
  s.route = std::make_shared<const autoware_planning_msgs::msg::LaneletRoute>(route);
  s.take_statuses();  // nothing yet; the subscription must be intra-process for the statuses to be read in the call
  if (!s.diagnostics_tap->get_intra_process_waitable()) {
    throw std::runtime_error("the selector's diagnostics tap is not intra-process");
  }
}

TrajectorySelectorStage::~TrajectorySelectorStage() = default;

std::int64_t TrajectorySelectorStage::fallback_period_ns() const { return impl_->fallback_period_ns; }

SelectorVerdict TrajectorySelectorStage::on_generative(
  const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
  set_node_time(*impl_->ranker_node, now_ns);
  impl_->concatenator->add_candidate(candidates);
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::MAIN);
}

SelectorVerdict TrajectorySelectorStage::on_fallback(const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
  set_node_time(*impl_->ranker_node, now_ns);
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::BACKUP);
}

std::map<std::string, std::int8_t> TrajectorySelectorStage::Impl::take_statuses()
{
  // The intra-process manager put each array into the tap's buffer inside publish(); execute() runs the
  // callback above on this thread (as PredictedTrajectoryTap does).
  const auto waitable = diagnostics_tap->get_intra_process_waitable();
  while (waitable && waitable->is_ready(nullptr)) {
    auto data = waitable->take_data();
    waitable->execute(data);
  }
  // Only the selector node's own statuses ("<node>: <status>"); another node of this process may publish
  // /diagnostics too.
  std::map<std::string, std::int8_t> statuses;
  const std::string prefix = std::string(node->get_name()) + ": ";
  for (const auto & status : tapped) {
    if (status.hardware_id != node->get_name() || status.name.rfind(prefix, 0) != 0) continue;
    statuses[status.name.substr(prefix.size())] = static_cast<std::int8_t>(status.level);
  }
  tapped.clear();
  return statuses;
}

autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories TrajectorySelectorStage::Impl::rank(
  const CandidateTrajectories & msg) const
{
  // SimpleTrajectoryRanker::trajectories_callback: the ranked prefixes in order, then the rest, score
  // (number of prefixes - index) for a ranked one and 0 otherwise.
  using autoware_internal_planning_msgs::msg::ScoredCandidateTrajectory;
  std::unordered_map<std::string, std::string> uuid_to_name;
  uuid_to_name.reserve(msg.generator_info.size());
  for (const auto & info : msg.generator_info) {
    uuid_to_name[autoware_utils_uuid::to_hex_string(info.generator_id)] = info.generator_name.data;
  }
  std::unordered_map<std::string, std::vector<ScoredCandidateTrajectory>> trajectories_per_prefix;
  for (const auto & prefix : ranked_generator_name_prefixes) trajectories_per_prefix[prefix] = {};
  std::vector<ScoredCandidateTrajectory> unranked_trajectories;
  for (const auto & trajectory : msg.candidate_trajectories) {
    ScoredCandidateTrajectory scored_trajectory;
    scored_trajectory.candidate_trajectory = trajectory;
    scored_trajectory.score = 0.0;
    bool matched = false;
    const auto generator_name_it = uuid_to_name.find(autoware_utils_uuid::to_hex_string(trajectory.generator_id));
    if (generator_name_it != uuid_to_name.end()) {
      for (size_t i = 0; i < ranked_generator_name_prefixes.size(); ++i) {
        const auto & prefix = ranked_generator_name_prefixes[i];
        if (generator_name_it->second.rfind(prefix, 0) == 0) {
          scored_trajectory.score = static_cast<double>(ranked_generator_name_prefixes.size() - i);
          trajectories_per_prefix[prefix].push_back(scored_trajectory);
          matched = true;
          break;
        }
      }
    }
    if (!matched) unranked_trajectories.push_back(scored_trajectory);
  }
  autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories scored_msg;
  scored_msg.generator_info = msg.generator_info;
  scored_msg.scored_candidate_trajectories.reserve(msg.candidate_trajectories.size());
  for (const auto & prefix : ranked_generator_name_prefixes) {
    const auto & trajectories = trajectories_per_prefix[prefix];
    scored_msg.scored_candidate_trajectories.insert(
      scored_msg.scored_candidate_trajectories.end(), trajectories.begin(), trajectories.end());
  }
  scored_msg.scored_candidate_trajectories.insert(
    scored_msg.scored_candidate_trajectories.end(), unranked_trajectories.begin(), unranked_trajectories.end());
  return scored_msg;
}

SelectorVerdict TrajectorySelectorStage::Impl::process_trajectories(
  const PlanningInputs & inputs, SelectorVerdict::Trigger trigger)
{
  // concatenate_and_validate
  SelectorVerdict verdict;
  verdict.trigger = trigger;
  verdict.node_name = node->get_name();
  const auto concatenated = concatenator->get_concatenated();
  verdict.candidates = concatenated.candidate_trajectories.size();
  if (concatenated.candidate_trajectories.empty()) {
    verdict.skipped = "No concatenated trajectories received yet";
    return verdict;
  }
  // take_validator_data: the traffic signals and the route may be null here (the node passes them as taken).
  validator::FilterContext context;
  context.odometry = inputs.odometry;
  context.predicted_objects = inputs.predicted_objects;
  context.acceleration = inputs.acceleration;
  context.traffic_light_signals = inputs.traffic_signals;
  context.route = route;
  context.lanelet_map = lanelet_map;
  if (!context.odometry) {
    verdict.skipped = "Failed to take odometry data";
    return verdict;
  }
  if (!context.predicted_objects) {
    verdict.skipped = "Failed to take predicted objects data";
    return verdict;
  }
  if (!context.acceleration) {
    verdict.skipped = "Failed to take acceleration data";
    return verdict;
  }
  if (!context.lanelet_map) {
    verdict.skipped = "Lanelet map is not available";
    return verdict;
  }
  if (context.lanelet_map->laneletLayer.empty()) {
    verdict.skipped = "Lanelet map does not contain any lanelets";
    return verdict;
  }
  const auto validated = validator->validate_trajectories(concatenated, context);
  verdict.validated = true;
  verdict.valid = validated.candidate_trajectories.size();
  verdict.statuses = take_statuses();

  // simple_trajectory_ranker, then trajectory_adapter_node::process
  const auto scored = rank(validated);
  if (scored.scored_candidate_trajectories.empty()) return verdict;
  const auto best = std::max_element(
    scored.scored_candidate_trajectories.begin(), scored.scored_candidate_trajectories.end(),
    [](const auto & a, const auto & b) { return a.score < b.score; });
  autoware_planning_msgs::msg::Trajectory trajectory;
  trajectory.header = best->candidate_trajectory.header;
  trajectory.points = best->candidate_trajectory.points;
  verdict.trajectory = std::move(trajectory);
  return verdict;
}
#endif  // LR_SELECTOR_SEPARATE_RANKER
}  // namespace lockstep_runner
