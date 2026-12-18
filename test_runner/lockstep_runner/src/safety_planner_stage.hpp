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

// The backup generator, autoware_safety_planner, as a function: SafetyPlannerNode::on_timer with its
// polling subscriptions replaced by PlanningInputs and its publisher by the return value. The node is
// only a thin shell around SafetyPlanner::plan (the library's class, which needs no node); the shell's
// input handling (is_data_ready, update_route_manager, update_input) and its output
// (publish_trajectories: Normal and Cautious in one CandidateTrajectories, an ego-only point where a
// side has no trajectory) are copied here. SafetyPlanner's headers are not installed: the runner
// includes the copies in src/vendor/autoware_safety_planner (see the README there).
//
// Built only where the underlay has autoware_safety_planner and the copies match it
// (LR_SAFETY_PLANNER, CMakeLists.txt). The header itself names no SafetyPlanner type, so that the
// runner's other translation units do not see the copied headers.

#ifndef LOCKSTEP_RUNNER__SAFETY_PLANNER_STAGE_HPP_
#define LOCKSTEP_RUNNER__SAFETY_PLANNER_STAGE_HPP_

#include "planning.hpp"

#include <autoware_internal_planning_msgs/msg/candidate_trajectories.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lockstep_runner
{
// The parameter files safety_planner.launch.xml hands the node, in its order, from the
// safety_planner_config_dir diffusion_planner.launch.xml passes (tier4_planning_launch's
// config/neural_net_planner/safety_planner), plus vehicle_info (VehicleInfoUtils, which psim hands
// every node as a global parameter file).
std::vector<std::string> safety_planner_param_files(
  const std::string & config_dir, const std::string & vehicle_info);

class SafetyPlannerStage
{
public:
  // external_velocity_limit_mps: what the node's ~/input/external_velocity_limit_mps
  // (/planning/scenario_planning/max_velocity_default, transient local) holds; nullopt when nothing
  // was published, so that the constraint takes its default_velocity_mps.
  SafetyPlannerStage(
    const std::vector<std::string> & param_files, const autoware_map_msgs::msg::LaneletMapBin & map_bin,
    std::int64_t now_ns, std::optional<double> external_velocity_limit_mps);
  ~SafetyPlannerStage();

  struct Result
  {
    // false when on_timer returned before planning (an input missing, or no RouteManager for the
    // ego's pose): the node publishes nothing then.
    bool published{false};
    // Why nothing was published, or plan()'s error (published: two ego-only candidates).
    std::string skipped;
    CandidateTrajectories output;
    bool normal{false}, cautious{false};  // whether each side has a trajectory (not the ego-only point)
  };

  // SafetyPlannerNode::on_timer at ROS time now_ns, on the latest inputs.
  Result process(const PlanningInputs & inputs, std::int64_t now_ns);

  // 1 / planning_frequency_hz. The node's timer runs at 10 Hz whatever the parameter says
  // (rclcpp::Rate(10.0) in its constructor); this returns that.
  std::int64_t period_ns() const;
  std::vector<std::string> constraint_generator_names() const;
  std::string trajectory_planner_name() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__SAFETY_PLANNER_STAGE_HPP_
