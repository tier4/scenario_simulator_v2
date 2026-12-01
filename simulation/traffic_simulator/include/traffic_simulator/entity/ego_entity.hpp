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
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <traffic_simulator_msgs/msg/entity_type.hpp>
#include <utility>
#include <vector>

namespace traffic_simulator
{
namespace entity
{
class EgoEntity : public VehicleEntity
{
  bool is_controlled_by_simulator_{false};
  std::optional<double> target_speed_;
  traffic_simulator_msgs::msg::BehaviorParameter behavior_parameter_;
  std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> polyline_trajectory_;

  virtual auto declareParameter(const std::string &, const bool &) -> bool = 0;

  template <typename ParameterType>
  auto declareParameter(const std::string &, const ParameterType &) -> ParameterType = delete;

  virtual auto enableAutowareControl() -> void = 0;

  virtual auto getParameter(const std::string &, const bool &) const -> bool = 0;

  virtual auto initialize(const geometry_msgs::msg::Pose &) -> void = 0;

  virtual auto initialized() const -> bool = 0;

  virtual auto plan(
    const geometry_msgs::msg::Pose & goal, const lanelet::Ids & route,
    const bool allow_goal_modification) -> void = 0;

  virtual auto plan(
    const geometry_msgs::msg::Pose & goal, const std::vector<geometry_msgs::msg::Pose> & waypoints,
    const bool allow_goal_modification) -> void = 0;

public:
  explicit EgoEntity() = delete;

  explicit EgoEntity(
    const std::string & name, const CanonicalizedEntityStatus &,
    const traffic_simulator_msgs::msg::VehicleParameters &);

  explicit EgoEntity(EgoEntity &&) = delete;

  explicit EgoEntity(const EgoEntity &) = delete;

  ~EgoEntity() override = default;

  auto operator=(EgoEntity &&) -> EgoEntity & = delete;

  auto operator=(const EgoEntity &) -> EgoEntity & = delete;

  auto getCurrentAction() const -> std::string override = 0;

  auto getCurrentPose() const -> const geometry_msgs::msg::Pose &;

  auto getDefaultDynamicConstraints() const
    -> const traffic_simulator_msgs::msg::DynamicConstraints & override;

  auto getBehaviorParameter() const -> traffic_simulator_msgs::msg::BehaviorParameter override;

  auto getEntityStatus(const double, const double) const -> const CanonicalizedEntityStatus;

  auto getEntityTypename() const -> const std::string & override;

  auto getObstacle() -> std::optional<traffic_simulator_msgs::msg::Obstacle> override;

  auto getRouteLanelets(double horizon = 100) -> lanelet::Ids override = 0;

  auto getWaypoints() -> const traffic_simulator_msgs::msg::WaypointsArray override;

  virtual auto updateFieldOperatorApplication() -> void = 0;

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

  virtual auto requestClearRoute() -> void = 0;

  auto requestReplanRoute(
    const std::vector<geometry_msgs::msg::PoseStamped> & route,
    const bool allow_goal_modification = false) -> void;

  virtual auto requestAutoModeForCooperation(const std::string & module_name, bool enable)
    -> void = 0;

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
    return declareParameter(name, default_value);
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

  virtual auto engage() -> void = 0;
  virtual auto isEngaged() const -> bool = 0;
  virtual auto isEngageable() const -> bool = 0;
  virtual auto sendCooperateCommand(const std::string & module_name, const std::string & command)
    -> void = 0;
  virtual auto getMinimumRiskManeuverBehaviorName() const -> std::string = 0;
  virtual auto getMinimumRiskManeuverStateName() const -> std::string = 0;
  virtual auto getEmergencyStateName() const -> std::string = 0;
  virtual auto getTurnIndicatorsCommandName() const -> std::string = 0;
};

template <typename Engine>
class BasicEgoEntity : public EgoEntity, private Engine
{
  auto declareParameter(const std::string & name, const bool & default_value) -> bool override
  {
    return Engine::template declare_parameter<bool>(name, default_value);
  }

  auto enableAutowareControl() -> void override { Engine::enableAutowareControl(); }

  auto getParameter(const std::string & name, const bool & default_value) const -> bool override
  {
    return Engine::template get_parameter_or<bool>(name, default_value);
  }

  auto initialize(const geometry_msgs::msg::Pose & pose) -> void override
  {
    Engine::initialize(pose);
  }

  auto initialized() const -> bool override { return Engine::initialized; }

  auto plan(
    const geometry_msgs::msg::Pose & goal, const lanelet::Ids & route,
    const bool allow_goal_modification) -> void override
  {
    Engine::plan(goal, route, allow_goal_modification);
  }

  auto plan(
    const geometry_msgs::msg::Pose & goal, const std::vector<geometry_msgs::msg::Pose> & waypoints,
    const bool allow_goal_modification) -> void override
  {
    Engine::plan(goal, waypoints, allow_goal_modification);
  }

public:
  template <typename... Ts>
  explicit BasicEgoEntity(
    const std::string & name, const CanonicalizedEntityStatus & entity_status,
    const traffic_simulator_msgs::msg::VehicleParameters & parameters, Ts &&... xs)
  : EgoEntity(name, entity_status, parameters), Engine(std::forward<decltype(xs)>(xs)...)
  {
  }

  auto engage() -> void override { Engine::engage(); }

  auto getCurrentAction() const -> std::string override { return Engine::getLegacyAutowareState(); }

  auto getEmergencyStateName() const -> std::string override
  {
    return Engine::minimum_risk_maneuver_state;
  }

  auto getMinimumRiskManeuverBehaviorName() const -> std::string override
  {
    return Engine::minimum_risk_maneuver_behavior;
  }

  auto getMinimumRiskManeuverStateName() const -> std::string override
  {
    return Engine::minimum_risk_maneuver_state;
  }

  auto getRouteLanelets(double /*unused horizon*/) -> lanelet::Ids override
  {
    lanelet::Ids ids{};

    for (const auto & point : Engine::getPathWithLaneId().points) {
      ids += point.lane_ids;
    }

    return ids;
  }

  auto getTurnIndicatorsCommandName() const -> std::string override
  {
    return Engine::getTurnIndicatorsCommandName();
  }

  auto isEngageable() const -> bool override { return Engine::engageable(); }

  auto isEngaged() const -> bool override { return Engine::engaged(); }

  auto requestAutoModeForCooperation(const std::string & module_name, bool enable) -> void override
  {
    Engine::requestAutoModeForCooperation(module_name, enable);
  }

  auto requestClearRoute() -> void override { Engine::clearRoute(); }

  auto sendCooperateCommand(const std::string & module_name, const std::string & command)
    -> void override
  {
    Engine::sendCooperateCommand(module_name, command);
  }

  auto setVelocityLimit(double value) -> void override
  {
    EgoEntity::setVelocityLimit(value);
    Engine::setVelocityLimit(value);
  }

  auto updateFieldOperatorApplication() -> void override { Engine::spinSome(); }
};
}  // namespace entity
}  // namespace traffic_simulator
#endif  // TRAFFIC_SIMULATOR__ENTITY__EGO_ENTITY_HPP_
