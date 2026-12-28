// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <behavior_tree_plugin/vehicle/behavior_tree.hpp>
#include <behavior_tree_plugin/vehicle/follow_lane_sequence/stop_at_stop_line_action.hpp>
#include <geometry/bounding_box.hpp>
#include <optional>
#include <scenario_simulator_exception/exception.hpp>
#include <string>
#include <traffic_simulator/utils/distance.hpp>
#include <traffic_simulator/utils/route.hpp>
#include <utility>
#include <vector>

namespace entity_behavior
{
namespace vehicle
{
namespace follow_lane_sequence
{
StopAtStopLineAction::StopAtStopLineAction(
  const std::string & name, const BT::NodeConfiguration & config)
: entity_behavior::VehicleActionNode(name, config)
{
}

const std::optional<traffic_simulator_msgs::msg::Obstacle> StopAtStopLineAction::calculateObstacle(
  const traffic_simulator_msgs::msg::WaypointsArray &)
{
  if (!distance_to_stopline_) {
    return std::nullopt;
  }
  if (distance_to_stopline_.value() < 0) {
    return std::nullopt;
  }
  if (distance_to_stopline_.value() > trajectory->getLength()) {
    return std::nullopt;
  }
  traffic_simulator_msgs::msg::Obstacle obstacle;
  obstacle.type = obstacle.ENTITY;
  obstacle.s = distance_to_stopline_.value();
  return obstacle;
}

const traffic_simulator_msgs::msg::WaypointsArray StopAtStopLineAction::calculateWaypoints()
{
  if (canonicalized_entity_status_->getTwist().linear.x >= 0) {
    traffic_simulator_msgs::msg::WaypointsArray waypoints;
    double horizon = getHorizon();
    const auto lanelet_pose = canonicalized_entity_status_->getLaneletPose();
    waypoints.waypoints = reference_trajectory->getTrajectory(
      lanelet_pose.s, lanelet_pose.s + horizon, waypoint_interval, lanelet_pose.offset);
    trajectory = std::make_unique<math::geometry::CatmullRomSubspline>(
      reference_trajectory, lanelet_pose.s, lanelet_pose.s + horizon);
    return waypoints;
  } else {
    return traffic_simulator_msgs::msg::WaypointsArray();
  }
}

std::optional<double> StopAtStopLineAction::calculateTargetSpeed(double current_velocity)
{
  if (!distance_to_stopline_) {
    return std::nullopt;
  }
  /**
   * @brief hard coded parameter!! 1.0 is a stop margin
   */
  double rest_distance =
    distance_to_stopline_.value() -
    (math::geometry::getDistancesFromCenterToEdge(vehicle_parameters.bounding_box).front + stop_margin);
  if (rest_distance < calculateStopDistance(behavior_parameter_.dynamic_constraints)) {
    return 0;
  }
  return current_velocity;
}

bool StopAtStopLineAction::checkPreconditions()
{
  if (
    request_ != traffic_simulator::behavior::Request::NONE &&
    request_ != traffic_simulator::behavior::Request::FOLLOW_LANE) {
    return false;
  } else if (!behavior_parameter_.see_around) {
    return false;
  } else {
    return true;
  }
}

BT::NodeStatus StopAtStopLineAction::doAction()
{
  const auto waypoints = calculateWaypoints();
  if (waypoints.waypoints.empty()) {
    return BT::NodeStatus::FAILURE;
  }
  if (trajectory == nullptr) {
    return BT::NodeStatus::FAILURE;
  }
  distance_to_stopline_ =
    traffic_simulator::distance::distanceToStopLine(route_lanelets_, *trajectory);
  const auto distance_to_front_entity = getDistanceToFrontEntity(*trajectory);
  if (!distance_to_stopline_) {
    return BT::NodeStatus::FAILURE;
  }
  if (distance_to_front_entity) {
    if (distance_to_front_entity.value() <= distance_to_stopline_.value()) {
      return BT::NodeStatus::FAILURE;
    }
  }
  if (
    const auto distance_to_stop_target =
      traffic_simulator::distance::distanceToNearestConflictingPose(
        route_lanelets_, *trajectory, *canonicalized_entity_status_, other_entity_status_)) {
    if (distance_to_stop_target.value() <= distance_to_stopline_.value()) {
      return BT::NodeStatus::FAILURE;
    }
  }
  if (
    const auto distance_to_yield = traffic_simulator::route::isNeedToRightOfWay(
                                     route_lanelets_, getOtherEntitiesCanonicalizedLaneletPoses())
                                     ? getYieldStopDistance(route_lanelets_)
                                     : std::nullopt) {
    if (distance_to_yield.value() <= distance_to_stopline_.value()) {
      return BT::NodeStatus::FAILURE;
    }
  }

  if (std::fabs(canonicalized_entity_status_->getTwist().linear.x) < velocity_epsilon) {
    if (distance_to_stopline_) {
      if (
        distance_to_stopline_.value() <=
        vehicle_parameters.bounding_box.dimensions.x + front_stopline_margin) {
        if (!target_speed_) {
          target_speed_ = traffic_simulator::route::speedLimit(route_lanelets_);
        }
        setCanonicalizedEntityStatus(calculateUpdatedEntityStatus(target_speed_.value()));
        setOutput("waypoints", waypoints);
        setOutput("obstacle", calculateObstacle(waypoints));
        return BT::NodeStatus::RUNNING;
      }
    }
  }
  auto target_linear_speed =
    calculateTargetSpeed(canonicalized_entity_status_->getTwist().linear.x);
  if (!target_linear_speed) {
    return BT::NodeStatus::FAILURE;
  }
  if (target_speed_) {
    if (target_speed_.value() > target_linear_speed.value()) {
      target_speed_ = target_linear_speed.value();
    }
  } else {
    target_speed_ = target_linear_speed.value();
  }
  setCanonicalizedEntityStatus(calculateUpdatedEntityStatus(target_speed_.value()));
  setOutput("waypoints", waypoints);
  setOutput("obstacle", calculateObstacle(waypoints));
  return BT::NodeStatus::RUNNING;
}
}  // namespace follow_lane_sequence
}  // namespace vehicle
}  // namespace entity_behavior
