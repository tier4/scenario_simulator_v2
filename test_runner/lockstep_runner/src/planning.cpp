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
#include <autoware/trajectory_adapter/trajectory_adapter_wrapper.hpp>
#include <autoware/trajectory_concatenator/trajectory_concatenator_wrapper.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_context.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_data.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_parameters.hpp>
#include <autoware/trajectory_modifier/trajectory_modifier_plugin_base.hpp>
#include <autoware/trajectory_modifier/utils.hpp>
#include <autoware/trajectory_ranker/trajectory_ranker_wrapper.hpp>
#include "lockstep_runner/ros_compat.hpp"

#include <autoware/trajectory_validator/detail/diagnostic.hpp>
#include <autoware/trajectory_validator/detail/risk_action.hpp>
#include <autoware/trajectory_validator/trajectory_validator_wrapper.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils_debug/time_keeper.hpp>
#include <autoware_utils_uuid/uuid_helper.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <pluginlib/class_loader.hpp>

#include <algorithm>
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
namespace ranker = autoware::trajectory_ranker;
using autoware_internal_planning_msgs::msg::CandidateTrajectory;
using autoware_internal_planning_msgs::msg::RiskLevel;
using autoware_internal_planning_msgs::msg::ValidationReport;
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
    planner_dir + "/mppi_optimizer.param.yaml"};
}

std::vector<std::string> selector_param_files(
  const std::string & config_dir, const std::string & vehicle_info)
{
  // trajectory_selector.launch.xml's files, plus vehicle_info: the node reads it through
  // VehicleInfoUtils, which psim hands every node as a global parameter file.
  const std::string dir = config_dir + "/planning/neural_net_planner/trajectory_selector";
  return {
    dir + "/selector.param.yaml", dir + "/concatenator.param.yaml", dir + "/validator.param.yaml",
    dir + "/ranker.param.yaml", dir + "/validator_diagnostic.param.yaml", vehicle_info};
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
  return impl_->process_trajectories(inputs, SelectorVerdict::Trigger::MAIN);
}

SelectorVerdict TrajectorySelectorStage::on_fallback(const PlanningInputs & inputs, std::int64_t now_ns)
{
  set_node_time(*impl_->node, now_ns);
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

  const auto input_trajectories = to_ranker_input_trajectories(report.valid_trajectories, report.validation_reports);
  ranker::RankerContext ranker_context;
  ranker_context.route_handler = route_handler;
  ranker_context.odometry = inputs.odometry;
  ranker_context.generator_info = report.valid_trajectories.generator_info;
  const auto scored = ranker->rank_trajectories(input_trajectories, ranker_context);
  const auto adapted = adapter->get_trajectory(scored);
  if (!adapted) return verdict;
  verdict.trajectory = adapted->trajectory;
  verdict.turn_indicators = adapted->turn_indicators;
  verdict.turn_indicators.stamp = node->now();
  return verdict;
}
}  // namespace lockstep_runner
