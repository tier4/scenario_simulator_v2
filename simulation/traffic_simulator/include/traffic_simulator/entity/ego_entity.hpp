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

#ifndef TRAFFIC_SIMULATOR__ENTITY__EGO_ENTITY_HPP_
#define TRAFFIC_SIMULATOR__ENTITY__EGO_ENTITY_HPP_

#include <algorithm>
#ifdef SSV2_HEADLESS_EGO
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_for_diffusion_planner.hpp>
#include <simple_vehicle_models/sim_model_perfect_trajectory_tracker.hpp>
#else
#include <concealer/field_operator_application.hpp>
#endif
#include <filesystem>
#include <get_parameter/get_parameter.hpp>
#include <memory>
#include <optional>
#include <string>
#include <traffic_simulator/api/configuration.hpp>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <traffic_simulator_msgs/msg/entity_type.hpp>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

namespace traffic_simulator
{
namespace entity
{
#ifdef SSV2_HEADLESS_EGO
// Headless EgoEntity: driven in-process by an injected Diffusion-Planner trajectory via a
// SimModelPerfectTrajectoryTracker (no concealer / FieldOperatorApplication, no Autoware launch,
// no ZeroMQ). The type name `EgoEntity` is preserved so every dynamic_cast<EgoEntity*> /
// is<EgoEntity> reference elsewhere compiles unchanged. rclcpp::Node is inherited privately (as
// FieldOperatorApplication was) to retain node-only calls (declare_parameter via setParameter,
// now(), get_parameter_or) without exposing a new public Node upcast.
class EgoEntity : public VehicleEntity, private rclcpp::Node
{
  bool is_controlled_by_simulator_{false};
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
#else
class EgoEntity : public VehicleEntity, private concealer::FieldOperatorApplication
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
#endif
  explicit EgoEntity() = delete;

  explicit EgoEntity(
    const std::string & name, const CanonicalizedEntityStatus &,
    const traffic_simulator_msgs::msg::VehicleParameters &, const Configuration &,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr &);

  explicit EgoEntity(EgoEntity &&) = delete;

  explicit EgoEntity(const EgoEntity &) = delete;

  ~EgoEntity() override = default;

  auto operator=(EgoEntity &&) -> EgoEntity & = delete;

  auto operator=(const EgoEntity &) -> EgoEntity & = delete;

  auto getCurrentAction() const -> std::string override;

  auto getCurrentPose() const -> const geometry_msgs::msg::Pose &;

  auto getDefaultDynamicConstraints() const
    -> const traffic_simulator_msgs::msg::DynamicConstraints & override;

  auto getBehaviorParameter() const -> traffic_simulator_msgs::msg::BehaviorParameter override;

  auto getEntityStatus(const double, const double) const -> const CanonicalizedEntityStatus;

  auto getEntityTypename() const -> const std::string & override;

  auto getObstacle() -> std::optional<traffic_simulator_msgs::msg::Obstacle> override;

  auto getRouteLanelets(double horizon = 100) -> lanelet::Ids override;

  auto getWaypoints() -> const traffic_simulator_msgs::msg::WaypointsArray override;

  auto updateFieldOperatorApplication() -> void;

  auto checkAndTriggerStuckJump() -> void;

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

  auto requestClearRoute() -> void;

  auto requestReplanRoute(
    const std::vector<geometry_msgs::msg::PoseStamped> & route,
    const bool allow_goal_modification = false) -> void;

  auto requestAutoModeForCooperation(const std::string & module_name, bool enable) -> void;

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

  template <typename ParameterType>
  auto setParameter(const std::string & name, const ParameterType & default_value = {})
    -> ParameterType
  {
    return declare_parameter<ParameterType>(name, default_value);
  }

  template <typename... Ts>
  auto setStatus(Ts &&... xs) -> void
  {
    if (status_->getTime() > 0 && not isControlledBySimulator()) {
      THROW_SEMANTIC_ERROR(
        "You cannot set entity status to the ego vehicle named ", std::quoted(status_->getName()),
        " after starting scenario.");
    } else {
      EntityBase::setStatus(std::forward<decltype(xs)>(xs)...);
    }
  }

  auto engage() -> void;
  auto isEngaged() const -> bool;
  auto isEngageable() const -> bool;
  auto sendCooperateCommand(const std::string & module_name, const std::string & command) -> void;
  auto getMinimumRiskManeuverBehaviorName() const -> std::string;
  auto getMinimumRiskManeuverStateName() const -> std::string;
  auto getEmergencyStateName() const -> std::string;
  auto getTurnIndicatorsCommandName() const -> std::string;

#ifdef SSV2_HEADLESS_EGO
  // --- Headless in-process injection API (Diffusion-Planner) ---
  // Inject the planned trajectory that the vehicle model tracks each step (see onUpdate).
  auto setDiffusionTrajectory(
    const rclcpp::Time & stamp, const autoware_planning_msgs::msg::Trajectory & trajectory) -> void;
  // Inject the control command the delay vehicle model integrates each step. Only valid when the
  // ego is driven by control commands; a trajectory is only valid otherwise.
  auto setControlCommand(double acceleration, double steering_angle) -> void;
  // Overwrite the ego's kinematic state at the current simulation time: the map pose (x, y, z, yaw),
  // the longitudinal velocity and acceleration, and the steering angle (as the vehicle reports it).
  // The delay model's internal state follows (see the definition for the delay queues). The next
  // update integrates one step from this state. Only valid when driven by control commands.
  auto setEgoState(
    double x, double y, double z, double yaw, double longitudinal_velocity,
    double longitudinal_acceleration, double steering_angle) -> void;
  // The steering angle of the delay model, as the vehicle reports it (the MPC's input). Before the
  // model is built on the first update, the angle it will be seeded with.
  auto getSteeringAngle() const -> double;
  // The wheel base the delay model integrates with.
  auto getVehicleModelWheelBase() const -> double;
  // The speed the scenario's initialization asked for (requestSpeedChange records it for the ego
  // without moving it), or nullopt when none was.
  auto getTargetSpeed() const -> std::optional<double>;
  // Inject the turn-indicator command surfaced by getTurnIndicatorsCommandName().
  auto setTurnIndicators(const autoware_vehicle_msgs::msg::TurnIndicatorsCommand & command) -> void;
#endif
};
}  // namespace entity
}  // namespace traffic_simulator
#endif  // TRAFFIC_SIMULATOR__ENTITY__EGO_ENTITY_HPP_
