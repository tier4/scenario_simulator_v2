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


#ifndef TRAFFIC_SIMULATOR__ENTITY__AUTOWARE_EGO_ENTITY_HPP_
#define TRAFFIC_SIMULATOR__ENTITY__AUTOWARE_EGO_ENTITY_HPP_

#include <concealer/field_operator_application.hpp>
#include <algorithm>
#include <filesystem>
#include <get_parameter/get_parameter.hpp>
#include <memory>
#include <optional>
#include <string>
#include <traffic_simulator/api/configuration.hpp>
#include <traffic_simulator/entity/ego_entity.hpp>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <traffic_simulator_msgs/msg/entity_type.hpp>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

namespace traffic_simulator
{
namespace entity
{
// The ego driven by a real Autoware through concealer (FieldOperatorApplication) and the ZeroMQ
// simulator backend: the EgoEntity of every non-headless simulation.
class AutowareEgoEntity : public EgoEntity, private concealer::FieldOperatorApplication
{
  bool is_controlled_by_simulator_{false};
  std::optional<double> target_speed_;
  traffic_simulator_msgs::msg::BehaviorParameter behavior_parameter_;
  std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> polyline_trajectory_;

  bool enable_stuck_jump_{false};
  double stuck_jump_distance_{0.1};
  double stuck_timeout_{7.0};
  double stuck_speed_threshold_{0.1};
  double slow_duration_{0.0};
  bool has_jumped_{false};
  bool teleport_requested_{false};
  int jump_count_{0};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr stuck_jump_marker_pub_;

public:
  explicit AutowareEgoEntity() = delete;

  explicit AutowareEgoEntity(
    const std::string & name, const CanonicalizedEntityStatus &,
    const traffic_simulator_msgs::msg::VehicleParameters &, const Configuration &,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr &);

  explicit AutowareEgoEntity(AutowareEgoEntity &&) = delete;

  explicit AutowareEgoEntity(const AutowareEgoEntity &) = delete;

  ~AutowareEgoEntity() override = default;

  auto operator=(AutowareEgoEntity &&) -> AutowareEgoEntity & = delete;

  auto operator=(const AutowareEgoEntity &) -> AutowareEgoEntity & = delete;

  auto getCurrentAction() const -> std::string override;

  auto getCurrentPose() const -> const geometry_msgs::msg::Pose & override;

  auto getDefaultDynamicConstraints() const
    -> const traffic_simulator_msgs::msg::DynamicConstraints & override;

  auto getBehaviorParameter() const -> traffic_simulator_msgs::msg::BehaviorParameter override;


  auto getEntityTypename() const -> const std::string & override;

  auto getObstacle() -> std::optional<traffic_simulator_msgs::msg::Obstacle> override;

  auto getRouteLanelets(double horizon = 100) -> lanelet::Ids override;

  auto getWaypoints() -> const traffic_simulator_msgs::msg::WaypointsArray override;

  auto updateFieldOperatorApplication() -> void override;

  auto checkAndTriggerStuckJump() -> void override;

  auto isTeleportRequested() const -> bool override;

  void onUpdate(double current_time, double step_time) override;

  void requestAcquirePosition(const CanonicalizedLaneletPose &) override;

  void requestAcquirePosition(
    const CanonicalizedLaneletPose &, const traffic_simulator::RouteOption &) override;

  void requestAcquirePosition(const geometry_msgs::msg::Pose &) override;

  void requestAcquirePosition(
    const geometry_msgs::msg::Pose &, const traffic_simulator::RouteOption &) override;

  void requestAssignRoute(const std::vector<CanonicalizedLaneletPose> &) override;

  void requestAssignRoute(
    const std::vector<CanonicalizedLaneletPose> &, const traffic_simulator::RouteOption &) override;

  void requestAssignRoute(const std::vector<geometry_msgs::msg::Pose> &) override;

  void requestAssignRoute(
    const std::vector<geometry_msgs::msg::Pose> &, const traffic_simulator::RouteOption &) override;

  auto requestFollowTrajectory(
    const std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> &) -> void override;

  auto requestLaneChange(const lanelet::Id) -> void override;

  auto requestLaneChange(const lane_change::Parameter &) -> void override;

  auto requestSpeedChange(
    const double, const speed_change::Transition, const speed_change::Constraint,
    const bool continuous) -> void override;

  auto requestSpeedChange(
    const speed_change::RelativeTargetSpeed &, const speed_change::Transition,
    const speed_change::Constraint, const bool continuous) -> void override;

  auto requestClearRoute() -> void override;

  auto requestReplanRoute(
    const std::vector<geometry_msgs::msg::PoseStamped> & route,
    const bool allow_goal_modification = false) -> void override;

  auto requestAutoModeForCooperation(const std::string & module_name, bool enable) -> void override;

  auto isControlledBySimulator() const -> bool override;

  auto setControlledBySimulator(bool state) -> void override
  {
    is_controlled_by_simulator_ = state;
  }

  auto setBehaviorParameter(const traffic_simulator_msgs::msg::BehaviorParameter &)
    -> void override;

  void requestSpeedChange(double, bool continuous) override;

  void requestSpeedChange(
    const speed_change::RelativeTargetSpeed & target_speed, bool continuous) override;

  auto setVelocityLimit(double) -> void override;

  auto setMapPose(const geometry_msgs::msg::Pose & map_pose) -> void override;

  auto engage() -> void override;
  auto isEngaged() const -> bool override;
  auto isEngageable() const -> bool override;
  auto sendCooperateCommand(const std::string & module_name, const std::string & command) -> void override;
  auto getMinimumRiskManeuverBehaviorName() const -> std::string override;
  auto getMinimumRiskManeuverStateName() const -> std::string override;
  auto getEmergencyStateName() const -> std::string override;
  auto getTurnIndicatorsCommandName() const -> std::string override;

protected:
  auto nodeHandle() -> rclcpp::Node & override { return *this; }
};
}  // namespace entity
}  // namespace traffic_simulator
#endif  // TRAFFIC_SIMULATOR__ENTITY__AUTOWARE_EGO_ENTITY_HPP_
