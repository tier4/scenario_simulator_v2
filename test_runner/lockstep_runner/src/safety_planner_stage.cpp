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

// A copy of the shell of autoware_safety_planner's node (safety_planner_node.cpp: on_timer,
// is_data_ready, update_route_manager, update_input, publish_trajectories) at pilot_auto_planning
// v3.1.0-alpha, with the polling subscriptions replaced by PlanningInputs and the publisher by the
// return value. The debug publishers and the planning factors are left out: nothing downstream of
// the selector reads them.

#include "safety_planner_stage.hpp"

#include "param_io.hpp"

// The copies in src/vendor/autoware_safety_planner (the package's src/, not installed).
#include "safety_planner.hpp"
#include "utils/route_tracking.hpp"

#include <autoware_safety_planner/safety_planner_parameters.hpp>
#include <autoware_utils_debug/time_keeper.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <exception>
#include <stdexcept>
#include <utility>

namespace lockstep_runner
{
namespace sp = autoware::safety_planner;

// SafetyPlannerNode's timer: rclcpp::Rate(10.0) in its constructor (planning_frequency_hz is not read
// there).
constexpr std::int64_t SAFETY_PLANNER_PERIOD_NS = 100'000'000;

std::vector<std::string> safety_planner_param_files(
  const std::string & config_dir, const std::string & vehicle_info)
{
  const std::string dir = config_dir + "/planning/neural_net_planner/safety_planner";
  return {
    dir + "/safety_planner.param.yaml",
    dir + "/constraint_generator/vehicle_kinematics.param.yaml",
    dir + "/constraint_generator/external_velocity_limit.param.yaml",
    dir + "/constraint_generator/lane_following_drivable_area.param.yaml",
    dir + "/constraint_generator/obstacle_stop.param.yaml",
    dir + "/constraint_generator/obstacle_slow_down.param.yaml",
    dir + "/trajectory_planner/frenet_sampling_based_planner.param.yaml",
    dir + "/trajectory_planner/reference_path_following_planner.param.yaml",
    vehicle_info};
}

struct SafetyPlannerStage::Impl
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<::safety_planner::ParamListener> param_listener;
  sp::Params params;
  sp::VehicleInfo vehicle_info;
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper;
  std::unique_ptr<sp::SafetyPlanner> planner;
  autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr map_bin;
  std::optional<double> external_velocity_limit_mps;
  // The node draws both with generate_uuid(); fixed ones keep the output the same between runs (the
  // ML planner's is all zeros).
  unique_identifier_msgs::msg::UUID normal_uuid{}, cautious_uuid{};
  // The node's context, carried between cycles.
  sp::SafetyPlannerInput input;
  std::optional<unique_identifier_msgs::msg::UUID> route_uuid_of_route_manager;
  autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr map_ptr_of_route_manager;
  // An exception out of on_timer ends the node's process (the component container dies with it); the
  // node then publishes nothing for the rest of the run.
  std::string died;

  bool update_route_manager(const autoware_planning_msgs::msg::LaneletRoute & route, const sp::Pose & current_pose);
  CandidateTrajectories to_candidates(const sp::SafetyPlannerResult & result) const;
};

SafetyPlannerStage::SafetyPlannerStage(
  const std::vector<std::string> & param_files, const autoware_map_msgs::msg::LaneletMapBin & map_bin,
  std::int64_t now_ns, std::optional<double> external_velocity_limit_mps)
: impl_(std::make_unique<Impl>())
{
  auto & s = *impl_;
  s.node = make_node("safety_planner_node", param_files, now_ns);
  s.vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(*s.node).getVehicleInfo();
  s.param_listener = std::make_shared<::safety_planner::ParamListener>(s.node->get_node_parameters_interface());
  s.params = s.param_listener->get_params();
  s.time_keeper = std::make_shared<autoware_utils_debug::TimeKeeper>(
    s.node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>("~/debug/processing_time_detail_ms", 1));
  s.planner = std::make_unique<sp::SafetyPlanner>(s.params, s.time_keeper);
  s.map_bin = std::make_shared<const autoware_map_msgs::msg::LaneletMapBin>(map_bin);
  s.external_velocity_limit_mps = external_velocity_limit_mps;
  s.normal_uuid.uuid.back() = 1;
  s.cautious_uuid.uuid.back() = 2;
}

SafetyPlannerStage::~SafetyPlannerStage() = default;

std::int64_t SafetyPlannerStage::period_ns() const { return SAFETY_PLANNER_PERIOD_NS; }

std::vector<std::string> SafetyPlannerStage::constraint_generator_names() const
{
  return impl_->planner->get_constraint_generator_plugin_names();
}

std::string SafetyPlannerStage::trajectory_planner_name() const
{
  return impl_->planner->get_trajectory_planner_plugin_name();
}

bool SafetyPlannerStage::Impl::update_route_manager(
  const autoware_planning_msgs::msg::LaneletRoute & route, const sp::Pose & current_pose)
{
  // Rebuild it when the route or the map is replaced, since the old one no longer applies
  const bool needs_create =
    !input.route_manager || route_uuid_of_route_manager != route.uuid || map_ptr_of_route_manager != map_bin;
  if (!needs_create) {
    try {
      input.route_manager = sp::track_current_lanelet(
        std::move(*input.route_manager), current_pose, params.ego_nearest_lanelet.dist_threshold_m,
        params.ego_nearest_lanelet.yaw_threshold_rad);
    } catch (const std::exception &) {
      input.route_manager = std::nullopt;
    }
    if (input.route_manager) {
      return true;
    }
    // "Failed to track current pose on the route. Re-creating RouteManager."
  }
  input.route_manager = sp::RouteManager::create(*map_bin, route, current_pose);
  if (!input.route_manager) {
    route_uuid_of_route_manager.reset();
    map_ptr_of_route_manager.reset();
    return false;
  }
  route_uuid_of_route_manager = route.uuid;
  map_ptr_of_route_manager = map_bin;
  return true;
}

CandidateTrajectories SafetyPlannerStage::Impl::to_candidates(const sp::SafetyPlannerResult & result) const
{
  autoware_planning_msgs::msg::Trajectory ego_only;
  ego_only.header.frame_id = "map";
  ego_only.header.stamp = input.odometry.header.stamp;
  ego_only.points.emplace_back().pose = input.odometry.pose.pose;

  CandidateTrajectories candidates;
  const auto add = [&](
                     const std::optional<sp::PlannedTrajectory> & planned,
                     const unique_identifier_msgs::msg::UUID & generator_id, const std::string & generator_name) {
    const auto & trajectory = planned ? planned->trajectory : ego_only;
    auto & candidate = candidates.candidate_trajectories.emplace_back();
    candidate.header = trajectory.header;
    candidate.generator_id = generator_id;
    candidate.points = trajectory.points;
    if (planned) {
      candidate.turn_indicators_command = planned->turn_indicators;
    }
    auto & generator_info = candidates.generator_info.emplace_back();
    generator_info.generator_id = generator_id;
    generator_info.generator_name.data = generator_name;
  };
  add(result.normal_trajectory, normal_uuid, "SafetyPlanner_Normal");
  add(result.cautious_trajectory, cautious_uuid, "SafetyPlanner_Cautious");
  return candidates;
}

SafetyPlannerStage::Result SafetyPlannerStage::process(const PlanningInputs & inputs, std::int64_t now_ns)
{
  auto & s = *impl_;
  Result result;
  if (!s.died.empty()) {
    result.skipped = "died: " + s.died;
    return result;
  }
  set_node_time(*s.node, now_ns);
  // is_data_ready (the vector map is there from the start)
  if (!inputs.route) {
    result.skipped = "waiting for route";
    return result;
  }
  if (!inputs.odometry) {
    result.skipped = "waiting for odometry";
    return result;
  }
  if (!inputs.acceleration) {
    result.skipped = "waiting for acceleration";
    return result;
  }
  if (!inputs.steering) {
    result.skipped = "waiting for steering";
    return result;
  }
  try {
    // update_input
    s.input.vehicle_info = s.vehicle_info;
    if (!s.update_route_manager(*inputs.route, inputs.odometry->pose.pose)) {
      result.skipped = "Failed to update RouteManager";
      return result;
    }
    s.input.odometry = *inputs.odometry;
    s.input.acceleration = *inputs.acceleration;
    s.input.steering = *inputs.steering;
    s.input.goal_pose = inputs.route->goal_pose;
    s.input.predicted_objects = inputs.predicted_objects;
    s.input.external_velocity_limit_mps = s.external_velocity_limit_mps;

    const auto planned = s.planner->plan(s.input);
    result.published = true;
    if (!planned) {
      result.skipped = planned.error();
      result.output = s.to_candidates(sp::SafetyPlannerResult{});
      return result;
    }
    result.normal = planned->normal_trajectory.has_value();
    result.cautious = planned->cautious_trajectory.has_value();
    result.output = s.to_candidates(*planned);
  } catch (const std::exception & e) {
    s.died = e.what();
    result = Result{};
    result.skipped = "died: " + s.died;
  }
  return result;
}
}  // namespace lockstep_runner
