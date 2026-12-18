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

// The planning side after the ML planner, as functions: the trajectory_modifier node (its plugins, in
// the order of plugin_names, on each candidate) and the trajectory_selector node (concatenator ->
// validator filters -> ranker -> adapter; where the ranker and the adapter are nodes of their own,
// LR_SELECTOR_SEPARATE_RANKER, those two as well). Each stage holds a node that is never spun: it carries the
// parameters the launch hands the node and a clock the runner sets before every call. The inputs the
// nodes poll from DDS are passed in by the runner instead (PlanningInputs).
//
// What still goes through DDS: the polling subscriptions the nodes create themselves and the runner
// cannot pass in -- the modifier context's external velocity limit / clear command / scenario max
// velocity, and MPPI's MPC predicted trajectory and velocity limit. psim delivers none that takes
// effect for these windows (max_velocity_default is inf, which the context drops; no scenario max
// velocity is published); the MPC predicted trajectory is the exception (see the runner).

#ifndef LOCKSTEP_RUNNER__PLANNING_HPP_
#define LOCKSTEP_RUNNER__PLANNING_HPP_

#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_planning_msgs/msg/candidate_trajectories.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lockstep_runner
{
using autoware_internal_planning_msgs::msg::CandidateTrajectories;

// What the modifier and the selector would have taken from their polling subscriptions at the moment
// a candidate arrives: the latest message of each topic. Null when nothing has been handed over yet.
struct PlanningInputs
{
  nav_msgs::msg::Odometry::ConstSharedPtr odometry;
  geometry_msgs::msg::AccelWithCovarianceStamped::ConstSharedPtr acceleration;
  autoware_vehicle_msgs::msg::SteeringReport::ConstSharedPtr steering;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr predicted_objects;
  autoware_perception_msgs::msg::TrackedObjects::ConstSharedPtr tracked_objects;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route;
  autoware_perception_msgs::msg::TrafficLightGroupArray::ConstSharedPtr traffic_signals;
};

// The parameter files the launch hands the two nodes (autoware_launch's tier4_planning_component and
// diffusion_planner.launch.xml), from the autoware_launch config folder.
std::vector<std::string> modifier_param_files(
  const std::string & config_dir, const std::string & simulator_model);
std::vector<std::string> selector_param_files(
  const std::string & config_dir, const std::string & vehicle_info);

// The max_vel external_velocity_limit_selector publishes at start (transient_local) when the launcher's
// diffusion_planner.launch.xml runs that node and feeds its output to the modifier's
// ~/input/external_velocity_limit_mps; nullopt where the modifier's input keeps its unpublished default.
std::optional<double> launcher_external_velocity_limit(const std::string & config_dir);

// SSv2's map as a LaneletMapBin (frame "map"). Not psim's /map/vector_map (map.hpp makes that one):
// only for a build without the replayer.
autoware_map_msgs::msg::LaneletMapBin make_headless_map_bin();

class TrajectoryModifierStage
{
public:
  TrajectoryModifierStage(
    const std::vector<std::string> & param_files,
    const autoware_map_msgs::msg::LaneletMapBin & map_bin, std::int64_t now_ns,
    const std::vector<std::string> & extra_arguments = {});
  ~TrajectoryModifierStage();

  struct Result
  {
    // false when the node would have skipped the message (no odometry or acceleration yet): nothing
    // goes to the selector then.
    bool published{false};
    std::string skipped;
    CandidateTrajectories output;
    // Short names of the plugins that returned Modified, per candidate in order (as the node's
    // "Trajectory was modified by" line lists them).
    std::vector<std::string> modified;
    int parameter_updates{0};  // 1 when update_params ran on this call
  };

  // TrajectoryModifier::on_trajectories on one CandidateTrajectories message, at ROS time now_ns.
  Result process(const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns);

  std::vector<std::string> plugin_names() const;
  rclcpp::Node::SharedPtr node() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// One cycle of the selector, returned instead of published.
struct SelectorVerdict
{
  enum class Trigger { MAIN, BACKUP };
  Trigger trigger{Trigger::MAIN};
  // false when process_trajectories returned before validating (nothing concatenated yet, or a
  // mandatory input missing): the node publishes nothing then, diagnostics included.
  bool validated{false};
  std::string skipped;
  std::size_t candidates{0};
  std::size_t valid{0};
  // The selected trajectory (/planning/trajectory); nullopt when the adapter has nothing (every
  // candidate filtered out).
  std::optional<autoware_planning_msgs::msg::Trajectory> trajectory;
  // Its turn indicators (/planning/turn_indicators_cmd) where the selector publishes them; nullopt where
  // the planner does (LR_SELECTOR_SEPARATE_RANKER).
  std::optional<autoware_vehicle_msgs::msg::TurnIndicatorsCommand> turn_indicators;
  // Every diagnostic status the validator tracks, by status name (e.g.
  // "trajectory_feasibility_filter_high_caution"), with the level TrajectoryValidatorDiagnostic
  // publishes for this cycle (diagnostic_msgs/DiagnosticStatus OK or ERROR). Empty when !validated.
  // These are the inputs of the MRM (autoware-main-e2e.yaml): ERROR on one of them is what the diag
  // graph turns into an MRM.
  std::map<std::string, std::int8_t> statuses;
  // The node name the statuses are published under ("<node>: <status>" in /diagnostics).
  std::string node_name;
  // The generator of the selected trajectory and its score, as the adapter logs them ("best generator:
  // ... score: ..."); empty where the adapter does not tell (LR_ADAPTER_BEST_GENERATOR unset) or nothing
  // was selected.
  std::string best_generator;
  float best_score{0.0F};
  // Each candidate the validator removed, as "<generator>:<status>|<status>": the statuses its active
  // filters gave it (the status name its action maps to in configured_actions, else the filter's
  // name). The node does not publish this; the diagnostics above go to ERROR only when every
  // candidate is removed. Empty when !validated or where the selector does not rank
  // (LR_SELECTOR_SEPARATE_RANKER).
  std::vector<std::string> rejected;

  std::vector<std::string> errors() const;  // status names at ERROR
  // The statuses as the node's DiagnosticsInterfaces publish them, in one array.
  diagnostic_msgs::msg::DiagnosticArray diagnostics(const builtin_interfaces::msg::Time & stamp) const;
};

class TrajectorySelectorStage
{
public:
  TrajectorySelectorStage(
    const std::vector<std::string> & param_files,
    const autoware_map_msgs::msg::LaneletMapBin & map_bin,
    const autoware_planning_msgs::msg::LaneletRoute & route, std::int64_t now_ns);
  ~TrajectorySelectorStage();

  // on_anchor_trajectories: a generative message (the modifier's output) arrives.
  SelectorVerdict on_generative(
    const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns);
  // on_fallback_timer: no generative message for fallback_period (the buffered candidates again).
  SelectorVerdict on_fallback(const PlanningInputs & inputs, std::int64_t now_ns);
#ifndef LR_SELECTOR_SEPARATE_RANKER
  // on_trajectories: a backup message (~/input/trajectories_backup, the safety planner's) arrives. It is
  // buffered; only when the fallback timer has fired since the last generative message (trigger mode
  // BACKUP) does the node select at once, and then it resets the timer. nullopt: buffered only.
  std::optional<SelectorVerdict> on_backup(
    const CandidateTrajectories & candidates, const PlanningInputs & inputs, std::int64_t now_ns);
#endif

  std::int64_t fallback_period_ns() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__PLANNING_HPP_
