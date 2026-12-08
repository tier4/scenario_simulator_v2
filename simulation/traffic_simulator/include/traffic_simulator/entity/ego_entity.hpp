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

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <iomanip>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <scenario_simulator_exception/exception.hpp>
#include <string>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <vector>

namespace traffic_simulator
{
namespace entity
{
// The ego vehicle. Two implementations exist side by side and the simulator picks one when the ego
// is spawned (API::spawn): AutowareEgoEntity (real Autoware through concealer, the default) and
// HeadlessEgoEntity (in-process vehicle model, used when Configuration::standalone_mode is set).
// Everything that handles "the ego" holds this type; the code specific to one implementation is in
// its own class.
class EgoEntity : public VehicleEntity
{
public:
  using VehicleEntity::VehicleEntity;

  explicit EgoEntity() = delete;
  explicit EgoEntity(EgoEntity &&) = delete;
  explicit EgoEntity(const EgoEntity &) = delete;
  ~EgoEntity() override = default;
  auto operator=(EgoEntity &&) -> EgoEntity & = delete;
  auto operator=(const EgoEntity &) -> EgoEntity & = delete;

  // The route and position requests, all four overloads each: declaring only the two-argument ones
  // (as VehicleEntity does) would hide the one-argument ones of EntityBase from callers of an
  // EgoEntity, as it did before the split.
  void requestAcquirePosition(const CanonicalizedLaneletPose &) override = 0;
  void requestAcquirePosition(
    const CanonicalizedLaneletPose &, const traffic_simulator::RouteOption &) override = 0;
  void requestAcquirePosition(const geometry_msgs::msg::Pose &) override = 0;
  void requestAcquirePosition(
    const geometry_msgs::msg::Pose &, const traffic_simulator::RouteOption &) override = 0;
  void requestAssignRoute(const std::vector<CanonicalizedLaneletPose> &) override = 0;
  void requestAssignRoute(
    const std::vector<CanonicalizedLaneletPose> &, const traffic_simulator::RouteOption &)
    override = 0;
  void requestAssignRoute(const std::vector<geometry_msgs::msg::Pose> &) override = 0;
  void requestAssignRoute(
    const std::vector<geometry_msgs::msg::Pose> &, const traffic_simulator::RouteOption &)
    override = 0;

  virtual auto getCurrentPose() const -> const geometry_msgs::msg::Pose & = 0;
  virtual auto updateFieldOperatorApplication() -> void = 0;
  virtual auto checkAndTriggerStuckJump() -> void = 0;
  virtual auto requestClearRoute() -> void = 0;
  virtual auto requestReplanRoute(
    const std::vector<geometry_msgs::msg::PoseStamped> & route,
    const bool allow_goal_modification = false) -> void = 0;
  virtual auto requestAutoModeForCooperation(const std::string & module_name, bool enable)
    -> void = 0;

  virtual auto engage() -> void = 0;
  virtual auto isEngaged() const -> bool = 0;
  virtual auto isEngageable() const -> bool = 0;
  virtual auto sendCooperateCommand(const std::string & module_name, const std::string & command)
    -> void = 0;
  virtual auto getMinimumRiskManeuverBehaviorName() const -> std::string = 0;
  virtual auto getMinimumRiskManeuverStateName() const -> std::string = 0;
  virtual auto getEmergencyStateName() const -> std::string = 0;
  virtual auto getTurnIndicatorsCommandName() const -> std::string = 0;

  template <typename ParameterType>
  auto setParameter(const std::string & name, const ParameterType & default_value = {})
    -> ParameterType
  {
    return nodeHandle().declare_parameter<ParameterType>(name, default_value);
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

  // --- Headless in-process injection API (Diffusion-Planner) ---
  // Only HeadlessEgoEntity implements these; on any other ego they throw a semantic error.
  // Inject the planned trajectory that the vehicle model tracks each step.
  virtual auto setDiffusionTrajectory(
    const rclcpp::Time &, const autoware_planning_msgs::msg::Trajectory &) -> void
  {
    throwNotHeadless("setDiffusionTrajectory");
  }
  // Inject the control command the delay vehicle model integrates each step.
  virtual auto setControlCommand(double, double) -> void { throwNotHeadless("setControlCommand"); }
  // Overwrite the ego's kinematic state at the current simulation time: the map pose (x, y, z,
  // yaw), the longitudinal velocity and acceleration, and the steering angle.
  virtual auto setEgoState(double, double, double, double, double, double, double) -> void
  {
    throwNotHeadless("setEgoState");
  }
  // The steering angle of the delay model, as the vehicle reports it (the MPC's input).
  virtual auto getSteeringAngle() const -> double { return throwNotHeadless<double>("getSteeringAngle"); }
  // The wheel base the delay model integrates with.
  virtual auto getVehicleModelWheelBase() const -> double
  {
    return throwNotHeadless<double>("getVehicleModelWheelBase");
  }
  // The speed the scenario's initialization asked for, or nullopt when none was.
  virtual auto getTargetSpeed() const -> std::optional<double>
  {
    return throwNotHeadless<std::optional<double>>("getTargetSpeed");
  }
  // Inject the turn-indicator command surfaced by getTurnIndicatorsCommandName().
  virtual auto setTurnIndicators(const autoware_vehicle_msgs::msg::TurnIndicatorsCommand &) -> void
  {
    throwNotHeadless("setTurnIndicators");
  }

protected:
  // The rclcpp::Node each implementation inherits privately, for the node-only calls above.
  virtual auto nodeHandle() -> rclcpp::Node & = 0;

private:
  template <typename Ret = void>
  [[noreturn]] static auto throwNotHeadless(const char * function) -> Ret
  {
    THROW_SEMANTIC_ERROR(
      function, " is available only on the headless ego (Configuration::standalone_mode).");
  }
};
}  // namespace entity
}  // namespace traffic_simulator
#endif  // TRAFFIC_SIMULATOR__ENTITY__EGO_ENTITY_HPP_
