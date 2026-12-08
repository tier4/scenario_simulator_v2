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


#ifndef TRAFFIC_SIMULATOR__ENTITY__HEADLESS_EGO_ENTITY_HPP_
#define TRAFFIC_SIMULATOR__ENTITY__HEADLESS_EGO_ENTITY_HPP_

#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_for_diffusion_planner.hpp>
#include <simple_vehicle_models/sim_model_perfect_trajectory_tracker.hpp>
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
// The ego driven in-process (no concealer / Autoware / ZeroMQ): by an injected Diffusion-Planner
// trajectory through a SimModelPerfectTrajectoryTracker, or by control commands through the delay
// model. rclcpp::Node is inherited privately (as FieldOperatorApplication is for
// AutowareEgoEntity) to keep the node-only calls (declare_parameter via setParameter, now(),
// get_parameter_or).
class HeadlessEgoEntity : public EgoEntity, private rclcpp::Node
{
  bool is_controlled_by_simulator_{false};
  bool replaying_{false};
  std::optional<double> target_speed_;
  traffic_simulator_msgs::msg::BehaviorParameter behavior_parameter_;
  std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> polyline_trajectory_;

  bool teleport_requested_{false};

  // Diffusion-Planner-driven vehicle model and injected commands.
  std::unique_ptr<SimModelPerfectTrajectoryTracker> vehicle_model_;

  // Driven by control commands instead of a trajectory when the global parameter
  // vehicle_model_type is DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER. Built on the first update,
  // because the model sizes its delay queues from the step time it is constructed with.
  using DelayModel =
    autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedForDiffusionPlanner;
  bool is_driven_by_control_command_{false};
  std::unique_ptr<DelayModel> delay_model_;
  double delay_model_step_time_{0.0};
  double commanded_acceleration_{0.0};
  double commanded_steering_angle_{0.0};
  // The wheel base the delay model integrates with (global parameter wheel_base, as
  // simple_sensor_simulator reads it), resolved once at construction.
  double delay_model_wheel_base_{0.0};
  // The steering angle to seed the delay model with (setEgoState); the rest of the seed is status_.
  double seed_steering_angle_{0.0};
  // The yaw in the initial frame setEgoState asked for, until the model is seeded with it.
  std::optional<double> seed_relative_yaw_;
  auto relativeYaw(double map_yaw) const -> double;
  auto makeDelayModel(double step_time) const -> std::unique_ptr<DelayModel>;
  auto seedDelayModel() -> void;
  auto updateByControlCommand(double step_time) -> void;
  autoware_vehicle_msgs::msg::TurnIndicatorsCommand turn_indicators_command_;
  bool initialized_{false};

  // Fixed map-frame reference captured at first onUpdate; the vehicle model integrates in this
  // initial frame (SimModelInterface is 2D, z is carried through world_relative_position_.z()).
  geometry_msgs::msg::Pose initial_pose_{};
  Eigen::Matrix3d initial_rotation_matrix_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d world_relative_position_{Eigen::Vector3d::Zero()};

public:
  explicit HeadlessEgoEntity() = delete;

  explicit HeadlessEgoEntity(
    const std::string & name, const CanonicalizedEntityStatus &,
    const traffic_simulator_msgs::msg::VehicleParameters &, const Configuration &,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr &);

  explicit HeadlessEgoEntity(HeadlessEgoEntity &&) = delete;

  explicit HeadlessEgoEntity(const HeadlessEgoEntity &) = delete;

  ~HeadlessEgoEntity() override = default;

  auto operator=(HeadlessEgoEntity &&) -> HeadlessEgoEntity & = delete;

  auto operator=(const HeadlessEgoEntity &) -> HeadlessEgoEntity & = delete;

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

  // Used by EgoBagReplayer: while true, the status is a recording written from outside and the
  // vehicle model is seeded from it each step instead of being integrated. This does not lower
  // isControlledBySimulator(): the headless ego always authors its own status in-process.
  auto setControlledBySimulator(bool state) -> void override { replaying_ = state; }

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

  // --- Headless in-process injection API (Diffusion-Planner) ---
  auto setDiffusionTrajectory(
    const rclcpp::Time & stamp, const autoware_planning_msgs::msg::Trajectory & trajectory)
    -> void override;
  auto setControlCommand(double acceleration, double steering_angle) -> void override;
  auto setEgoState(
    double x, double y, double z, double yaw, double longitudinal_velocity,
    double longitudinal_acceleration, double steering_angle) -> void override;
  auto getSteeringAngle() const -> double override;
  auto getVehicleModelWheelBase() const -> double override;
  auto getTargetSpeed() const -> std::optional<double> override;
  auto setTurnIndicators(const autoware_vehicle_msgs::msg::TurnIndicatorsCommand & command)
    -> void override;

protected:
  auto nodeHandle() -> rclcpp::Node & override { return *this; }
};
}  // namespace entity
}  // namespace traffic_simulator
#endif  // TRAFFIC_SIMULATOR__ENTITY__HEADLESS_EGO_ENTITY_HPP_
