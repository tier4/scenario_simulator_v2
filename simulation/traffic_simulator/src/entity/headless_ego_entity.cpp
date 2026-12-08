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

// HeadlessEgoEntity: the ego driven in-process, chosen when the ego is spawned in a standalone
// (Configuration::standalone_mode) simulation. The Autoware-driven implementation is
// AutowareEgoEntity (autoware_ego_entity.cpp).
//
// There is no concealer / FieldOperatorApplication coupling here: no Autoware launch, no ZeroMQ,
// no ROS control loop. The ego is driven by a Diffusion-Planner trajectory injected through
// setDiffusionTrajectory() and integrated by a SimModelPerfectTrajectoryTracker, or by control
// commands integrated by the delay model. The Autoware-facing methods are stubbed.

#include <algorithm>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <cctype>
#include <cmath>
#include <deque>
#include <geometry/quaternion/euler_to_quaternion.hpp>
#include <geometry/quaternion/get_rotation_matrix.hpp>
#include <geometry/quaternion/operator.hpp>
#include <geometry/quaternion/quaternion_to_euler.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <iomanip>
#include <memory>
#include <optional>
#include <scenario_simulator_exception/exception.hpp>
#include <string>
#include <traffic_simulator/entity/headless_ego_entity.hpp>
#include <traffic_simulator/utils/pose.hpp>
#include <traffic_simulator/utils/route.hpp>
#include <traffic_simulator_msgs/msg/waypoints_array.hpp>
#include <vector>

namespace
{
// rclcpp node names must match [A-Za-z_][A-Za-z0-9_]* ; sanitize the entity name into a valid one.
auto makeNodeName(const std::string & entity_name) -> std::string
{
  std::string sanitized = "ego_entity";
  for (const char c : entity_name) {
    sanitized += (std::isalnum(static_cast<unsigned char>(c)) || c == '_') ? c : '_';
  }
  return sanitized;
}
}  // namespace

namespace traffic_simulator
{
namespace entity
{
HeadlessEgoEntity::HeadlessEgoEntity(
  const std::string & name, const CanonicalizedEntityStatus & entity_status,
  const traffic_simulator_msgs::msg::VehicleParameters & parameters,
  const Configuration & configuration,
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_parameters)
: EgoEntity(name, entity_status, parameters),
  rclcpp::Node(makeNodeName(name), rclcpp::NodeOptions())
{
  // Autoware launch / concealer configuration is intentionally absent in the headless build.
  static_cast<void>(configuration);
  static_cast<void>(node_parameters);
  turn_indicators_command_.command = autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE;

  // Build the in-process vehicle model anchored at the spawn pose (fixed initial-frame reference).
  // status_ is already populated by the VehicleEntity/EntityBase base constructors.
  vehicle_model_ = std::make_unique<SimModelPerfectTrajectoryTracker>(0.0 /* no delay */);
  initial_pose_ = status_->getMapPose();
  initial_rotation_matrix_ = math::geometry::getRotationMatrix(initial_pose_.orientation);
  vehicle_model_->setInitialReference(initial_pose_, initial_rotation_matrix_);
  const auto vehicle_model_type =
    common::getParameter<std::string>("vehicle_model_type", "PERFECT_TRAJECTORY_TRACKER");
  if (vehicle_model_type == "DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER") {
    is_driven_by_control_command_ = true;
    // As simple_sensor_simulator: the global parameter wheel_base, which the vehicle description's
    // vehicle_info.param.yaml provides (scenario_test_runner.launch.py passes it with
    // simulator_model.param.yaml), else the scenario's axles. The axles of a generated scenario
    // need not be the vehicle's, so say which one is used.
    const auto axle_spacing = vehicle_parameters.axles.front_axle.position_x -
                              vehicle_parameters.axles.rear_axle.position_x;
    if (common::getParameterNode().has_parameter("wheel_base")) {
      delay_model_wheel_base_ = common::getParameter<double>("wheel_base", axle_spacing);
    } else {
      delay_model_wheel_base_ = axle_spacing;
      RCLCPP_WARN(
        get_logger(),
        "No global parameter wheel_base (vehicle_info.param.yaml): the delay vehicle model uses "
        "the scenario's axle spacing %f m",
        axle_spacing);
    }
  } else if (vehicle_model_type != "PERFECT_TRAJECTORY_TRACKER") {
    THROW_SEMANTIC_ERROR(
      "The headless ego supports vehicle_model_type PERFECT_TRAJECTORY_TRACKER and "
      "DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER, but ",
      vehicle_model_type, " was specified");
  }
  // The ego status is authored in-process from here on; bypass the post-scenario setStatus guard.
  is_controlled_by_simulator_ = true;
  initialized_ = true;
}

auto HeadlessEgoEntity::engage() -> void {}

auto HeadlessEgoEntity::isEngaged() const -> bool { return true; }

auto HeadlessEgoEntity::isEngageable() const -> bool { return true; }

auto HeadlessEgoEntity::sendCooperateCommand(const std::string &, const std::string &) -> void {}

auto HeadlessEgoEntity::requestAutoModeForCooperation(const std::string &, bool) -> void {}

auto HeadlessEgoEntity::getMinimumRiskManeuverBehaviorName() const -> std::string { return ""; }

auto HeadlessEgoEntity::getMinimumRiskManeuverStateName() const -> std::string { return ""; }

auto HeadlessEgoEntity::getEmergencyStateName() const -> std::string { return ""; }

auto HeadlessEgoEntity::getTurnIndicatorsCommandName() const -> std::string
{
  switch (turn_indicators_command_.command) {
    case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE:
      return "DISABLE";
    case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_LEFT:
      return "ENABLE_LEFT";
    case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_RIGHT:
      return "ENABLE_RIGHT";
    case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::NO_COMMAND:
      return "NO_COMMAND";
    default:
      return "";
  }
}

auto HeadlessEgoEntity::getCurrentAction() const -> std::string { return ""; }

auto HeadlessEgoEntity::getBehaviorParameter() const -> traffic_simulator_msgs::msg::BehaviorParameter
{
  return behavior_parameter_;
}

auto HeadlessEgoEntity::getEntityTypename() const -> const std::string &
{
  static const std::string result = "EgoEntity";
  return result;
}

auto HeadlessEgoEntity::getObstacle() -> std::optional<traffic_simulator_msgs::msg::Obstacle>
{
  return std::nullopt;
}

auto HeadlessEgoEntity::getRouteLanelets(double /*unused horizon*/) -> lanelet::Ids
{
  // Headless: no Autoware path. Route lanelets are supplied by the route sidecar at R1c.
  return lanelet::Ids{};
}

auto HeadlessEgoEntity::getCurrentPose() const -> const geometry_msgs::msg::Pose &
{
  return status_->getMapPose();
}

auto HeadlessEgoEntity::getWaypoints() -> const traffic_simulator_msgs::msg::WaypointsArray
{
  return traffic_simulator_msgs::msg::WaypointsArray{};
}

auto HeadlessEgoEntity::updateFieldOperatorApplication() -> void {}

auto HeadlessEgoEntity::isTeleportRequested() const -> bool { return teleport_requested_; }

auto HeadlessEgoEntity::checkAndTriggerStuckJump() -> void { teleport_requested_ = false; }

void HeadlessEgoEntity::onUpdate(double current_time, double step_time)
{
  using math::geometry::convertEulerAngleToQuaternion;
  using math::geometry::operator*;

  EntityBase::onUpdate(current_time, step_time);

  if (replaying_) {
    // The status is a recording that was just written from outside (EgoBagReplayer). Keep it,
    // advance the time, and seed the delay model from it so that the step after the replay
    // continues from the replayed state.
    if (not is_driven_by_control_command_) {
      THROW_SEMANTIC_ERROR(
        "Replaying a recording needs vehicle_model_type DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER");
    }
    if (delay_model_) {
      seedDelayModel();
    }
    auto replayed_status = static_cast<EntityStatus>(*status_);
    replayed_status.time = current_time + step_time;
    setStatus(replayed_status, status_->getLaneletIds());
    EntityBase::onPostUpdate(current_time, step_time);
    return;
  }

  // 1. Current map pose -> initial-frame relative position (z preserved through the R^T/R roundtrip;
  //    SimModelInterface is 2D so z is carried outside the model state).
  const auto & map_pose = status_->getMapPose();
  world_relative_position_ =
    initial_rotation_matrix_.transpose() * Eigen::Vector3d(
                                             map_pose.position.x - initial_pose_.position.x,
                                             map_pose.position.y - initial_pose_.position.y,
                                             map_pose.position.z - initial_pose_.position.z);

  // 2. Step the vehicle model with the injected Diffusion-Planner trajectory. With no trajectory
  //    injected update() is a no-op (holds position), so this is safe before a trajectory arrives.
  if (is_driven_by_control_command_) {
    updateByControlCommand(step_time);
  } else {
    vehicle_model_->setStateZInitialFrame(world_relative_position_.z());
    vehicle_model_->setGear(autoware_vehicle_msgs::msg::GearCommand::DRIVE);
    vehicle_model_->update(step_time);
  }
  SimModelInterface & model = is_driven_by_control_command_
                                ? static_cast<SimModelInterface &>(*delay_model_)
                                : static_cast<SimModelInterface &>(*vehicle_model_);
  world_relative_position_.x() = model.getX();
  world_relative_position_.y() = model.getY();

  // 3. Reconstruct the map-frame pose (EgoEntitySimulation::getCurrentPose equivalent).
  const Eigen::Vector3d relative_position = initial_rotation_matrix_ * world_relative_position_;
  geometry_msgs::msg::Vector3 rpy;
  rpy.z = model.getYaw();
  geometry_msgs::msg::Pose updated_pose;
  updated_pose.position.x = initial_pose_.position.x + relative_position.x();
  updated_pose.position.y = initial_pose_.position.y + relative_position.y();
  updated_pose.position.z = initial_pose_.position.z + relative_position.z();
  updated_pose.orientation = initial_pose_.orientation * convertEulerAngleToQuaternion(rpy);

  // 4. Assemble the updated status and canonicalize against the current lanelets (z snaps to the
  //    lanelet spline on the next step's R^T roundtrip via world_relative_position_.z()).
  auto updated_status = static_cast<EntityStatus>(*status_);
  updated_status.time = current_time + step_time;
  updated_status.pose = updated_pose;
  updated_status.lanelet_pose_valid = false;
  updated_status.action_status.twist.linear.x = model.getVx();
  updated_status.action_status.twist.angular.z = model.getWz();
  updated_status.action_status.accel.linear.x = model.getAx();
  setStatus(updated_status, status_->getLaneletIds());

  EntityBase::onPostUpdate(current_time, step_time);
}

void HeadlessEgoEntity::requestAcquirePosition(const CanonicalizedLaneletPose & lanelet_pose)
{
  traffic_simulator::RouteOption option;
  option.allow_goal_modification = get_parameter_or<bool>("allow_goal_modification", false);
  return requestAcquirePosition(lanelet_pose, option);
}

void HeadlessEgoEntity::requestAcquirePosition(const geometry_msgs::msg::Pose & map_pose)
{
  traffic_simulator::RouteOption option;
  option.allow_goal_modification = get_parameter_or<bool>("allow_goal_modification", false);
  return requestAcquirePosition(map_pose, option);
}

void HeadlessEgoEntity::requestAcquirePosition(
  const CanonicalizedLaneletPose & lanelet_pose, const traffic_simulator::RouteOption & option)
{
  requestAssignRoute({lanelet_pose}, option);
}

void HeadlessEgoEntity::requestAcquirePosition(
  const geometry_msgs::msg::Pose & map_pose, const traffic_simulator::RouteOption & option)
{
  requestAssignRoute({map_pose}, option);
}

void HeadlessEgoEntity::requestAssignRoute(const std::vector<CanonicalizedLaneletPose> & route)
{
  traffic_simulator::RouteOption option;
  option.allow_goal_modification = get_parameter_or<bool>("allow_goal_modification", false);
  std::vector<geometry_msgs::msg::Pose> route_poses;
  for (const auto & lanelet_pose : route) {
    route_poses.push_back(static_cast<geometry_msgs::msg::Pose>(lanelet_pose));
  }
  return requestAssignRoute(route_poses, option);
}

void HeadlessEgoEntity::requestAssignRoute(const std::vector<geometry_msgs::msg::Pose> & route)
{
  traffic_simulator::RouteOption option;
  option.allow_goal_modification = get_parameter_or<bool>("allow_goal_modification", false);
  return requestAssignRoute(route, option);
}

void HeadlessEgoEntity::requestAssignRoute(
  const std::vector<CanonicalizedLaneletPose> &, const traffic_simulator::RouteOption &)
{
  // Headless: goal/route handling is delegated to the route sidecar (R1c); no Autoware planner.
}

void HeadlessEgoEntity::requestAssignRoute(
  const std::vector<geometry_msgs::msg::Pose> &, const traffic_simulator::RouteOption &)
{
  // Headless: goal/route handling is delegated to the route sidecar (R1c); no Autoware planner.
}

auto HeadlessEgoEntity::isControlledBySimulator() const -> bool { return is_controlled_by_simulator_; }

auto HeadlessEgoEntity::requestFollowTrajectory(
  const std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> & parameter) -> void
{
  polyline_trajectory_ = parameter;
  VehicleEntity::requestFollowTrajectory(parameter);
  is_controlled_by_simulator_ = true;
}

auto HeadlessEgoEntity::requestLaneChange(const lanelet::Id) -> void
{
  THROW_SEMANTIC_ERROR(
    "From scenario, a lane change was requested to Ego type entity ", std::quoted(name),
    " In general, such a request is an error, since Ego cars make autonomous decisions about "
    "everything but their destination");
}

auto HeadlessEgoEntity::requestLaneChange(const traffic_simulator::lane_change::Parameter &) -> void
{
  THROW_SEMANTIC_ERROR(
    "From scenario, a lane change was requested to Ego type entity ", std::quoted(name),
    " In general, such a request is an error, since Ego cars make autonomous decisions about "
    "everything but their destination");
}

auto HeadlessEgoEntity::requestSpeedChange(
  const double target_speed, const speed_change::Transition, const speed_change::Constraint,
  const bool) -> void
{
  requestSpeedChange(target_speed, false);
}

auto HeadlessEgoEntity::requestSpeedChange(
  const speed_change::RelativeTargetSpeed &, const speed_change::Transition,
  const speed_change::Constraint, const bool) -> void
{
  THROW_SEMANTIC_ERROR(
    "The traffic_simulator's request to set speed to the Ego type entity is for initialization "
    "purposes only.");
}

auto HeadlessEgoEntity::requestClearRoute() -> void {}

auto HeadlessEgoEntity::requestReplanRoute(const std::vector<geometry_msgs::msg::PoseStamped> &, const bool)
  -> void
{
  // Headless: route replanning is delegated to the route sidecar (R1c); no Autoware planner.
}

auto HeadlessEgoEntity::getDefaultDynamicConstraints() const
  -> const traffic_simulator_msgs::msg::DynamicConstraints &
{
  THROW_SEMANTIC_ERROR("getDefaultDynamicConstraints function does not support EgoEntity");
}

auto HeadlessEgoEntity::setBehaviorParameter(
  const traffic_simulator_msgs::msg::BehaviorParameter & behavior_parameter) -> void
{
  behavior_parameter_ = behavior_parameter;
}

auto HeadlessEgoEntity::requestSpeedChange(double value, bool /* continuous */) -> void
{
  if (status_->getTime() > 0.0) {
    THROW_SEMANTIC_ERROR("You cannot set target speed to the ego vehicle after starting scenario.");
  } else {
    target_speed_ = value;
  }
}

auto HeadlessEgoEntity::requestSpeedChange(
  const speed_change::RelativeTargetSpeed & /*target_speed*/, bool /*continuous*/) -> void
{
  THROW_SEMANTIC_ERROR(
    "The traffic_simulator's request to set speed to the Ego type entity is for initialization "
    "purposes only.");
}

auto HeadlessEgoEntity::setVelocityLimit(double value) -> void
{
  behavior_parameter_.dynamic_constraints.max_speed = value;
}

auto HeadlessEgoEntity::setMapPose(const geometry_msgs::msg::Pose & map_pose) -> void
{
  auto entity_status = static_cast<EntityStatus>(*status_);
  entity_status.pose = map_pose;
  entity_status.lanelet_pose_valid = false;
  status_->set(
    entity_status, helper::getUniqueValues(getRouteLanelets()),
    getDefaultMatchingDistanceForLaneletPoseCalculation());
}

auto HeadlessEgoEntity::makeDelayModel(double step_time) const -> std::unique_ptr<DelayModel>
{
  // Same parameter names and defaults as simple_sensor_simulator's EgoEntitySimulation, so the
  // simulator_model.param.yaml a vehicle description releases configures both alike.
  using common::getParameter;
  const auto version =
    getParameter<int>("delay_steer_acc_geared_for_diffusion_planner.version", 1);
  const auto ns =
    "delay_steer_acc_geared_for_diffusion_planner.v" + std::to_string(version) + ".";
  auto model = std::make_unique<DelayModel>(
    getParameter("vel_lim", vehicle_parameters.performance.max_speed),
    getParameter("steer_lim", vehicle_parameters.axles.front_axle.max_steering),
    getParameter("vel_rate_lim", vehicle_parameters.performance.max_acceleration),
    getParameter("steer_rate_lim", 5.0), delay_model_wheel_base_, step_time,
    getParameter<double>(ns + "acc_time_delay", 0.1),
    getParameter<double>(ns + "acc_time_constant", 0.1),
    getParameter<double>(ns + "steer_time_delay", 0.24),
    getParameter<double>(ns + "steer_time_constant", 0.27),
    getParameter<double>(ns + "steer_dead_band", 0.0),
    getParameter<double>(ns + "steer_bias", 0.0),
    getParameter<double>(ns + "debug_acc_scaling_factor", 1.0),
    getParameter<double>(ns + "debug_steer_scaling_factor", 1.0),
    getParameter<double>(ns + "k_us", 0.0), getParameter<double>(ns + "xy_heading_rate_coeff", 0.0),
    getParameter<bool>(ns + "use_rk4", false));
  // The terms simple_sensor_simulator sets after construction, with its keys and defaults. The
  // defaults equal the model's member initializers (no hold, no structure terms), so a version
  // without these keys (j6_gen2 v3 has none) behaves exactly as if they were not called.
  model->setStartDeadTime(getParameter<double>(ns + "start_dead_time", 0.0));
  model->setFirstStartDeadTime(getParameter<double>(ns + "first_start_dead_time", 0.0));
  model->setStateFeedbackDelay(getParameter<bool>(ns + "state_feedback_delay", true));
  model->setStructure(
    getParameter<double>(ns + "yaw_steer_time_constant", 0.0),
    getParameter<double>(ns + "yaw_steer_time_constant_per_speed", 0.0),
    getParameter<double>(ns + "course_lead_time", 0.0),
    getParameter<double>(ns + "steer_us_comp", 0.0),
    getParameter<double>(ns + "decel_scaling_factor", -1.0),
    getParameter<double>(ns + "decel_time_constant", -1.0));
  return model;
}

auto HeadlessEgoEntity::relativeYaw(double map_yaw) const -> double
{
  // The inverse of onUpdate's reconstruction of the map orientation, initial_orientation * Rz(yaw),
  // whose map yaw is the heading of R0 (cos yaw, sin yaw, 0) = cos yaw c0 + sin yaw c1 projected
  // onto the map's xy plane. simple_sensor_simulator seeds with the yaw of R0^T R(orientation)
  // instead, which is not this inverse when the spawn pose is tilted (on a slope) and the given
  // orientation is not tilted the same way, so a state set with it would turn on the next step.
  const Eigen::Vector3d c0 = initial_rotation_matrix_.col(0);
  const Eigen::Vector3d c1 = initial_rotation_matrix_.col(1);
  const double cross0 = std::cos(map_yaw) * c0.y() - std::sin(map_yaw) * c0.x();
  const double cross1 = std::cos(map_yaw) * c1.y() - std::sin(map_yaw) * c1.x();
  // cos(yaw) cross0 + sin(yaw) cross1 = 0 has two solutions; take the one heading along map_yaw.
  const double yaw = std::atan2(-cross0, cross1);
  const Eigen::Vector3d heading = std::cos(yaw) * c0 + std::sin(yaw) * c1;
  return heading.x() * std::cos(map_yaw) + heading.y() * std::sin(map_yaw) < 0.0
           ? std::atan2(cross0, -cross1)
           : yaw;
}

auto HeadlessEgoEntity::seedDelayModel() -> void
{
  using math::geometry::convertQuaternionToEulerAngle;

  // The state comes from status_ (the pose, speed and acceleration) and seed_steering_angle_, the
  // same quantities simple_sensor_simulator's EgoEntitySimulation::overwrite seeds a replayed ego
  // with: [X, Y, YAW, VX, STEER, ACCX, PEDAL_ACCX], in the initial frame.
  const auto & map_pose = status_->getMapPose();
  const Eigen::Vector3d relative_position =
    initial_rotation_matrix_.transpose() * Eigen::Vector3d(
                                             map_pose.position.x - initial_pose_.position.x,
                                             map_pose.position.y - initial_pose_.position.y,
                                             map_pose.position.z - initial_pose_.position.z);
  // The yaw: the one setEgoState asked for, else the status' map yaw taken back to the initial
  // frame (see relativeYaw).
  const double relative_yaw = seed_relative_yaw_.value_or(
    relativeYaw(convertQuaternionToEulerAngle(map_pose.orientation).z));
  seed_relative_yaw_.reset();
  const double acceleration = status_->getAccel().linear.x;
  Eigen::VectorXd state = Eigen::VectorXd::Zero(delay_model_->getDimX());
  state(0) = relative_position.x();
  state(1) = relative_position.y();
  state(2) = relative_yaw;
  state(3) = status_->getTwist().linear.x;
  state(5) = acceleration;
  state(6) = acceleration;
  delay_model_->setState(state);

  // The delay queues: the vehicle is taken to have held this state for the whole delay window, so
  // nothing from before the seed reaches the model afterwards.
  // - The state histories (STEER and PEDAL_ACCX, read at t - delay) hold the seeded values.
  // - The command queues hold the commands that keep them: the steering angle and the acceleration.
  //   As holdSteer does for the steering, the command scaling factors are not inverted, so with a
  //   debug_*_scaling_factor other than 1 the actuator relaxes toward factor x value once the
  //   queued commands come out (j6_gen2 v3 at 30 Hz: the acceleration queue is empty because
  //   acc_time_delay is 0, the steering queue has one slot).
  // - The commands pending in the queues before the seed are dropped. The current command
  //   (setControlCommand) is kept: it enters the queues on the next update.
  // VX must be in place before holdSteer, which converts the reported angle to the actuator angle
  // with the speed-dependent understeer ratio.
  delay_model_->holdSteer(seed_steering_angle_);
  delay_model_->resetStateQueues();
  delay_model_->setInputQueues(
    std::deque<double>(delay_model_->getAccQueueSize(), acceleration),
    std::deque<double>(delay_model_->getSteerQueueSize(), seed_steering_angle_));
  // Not reset (the model has no way to): the start-hold counters of setStartDeadTime. They are
  // inert while start_dead_time and first_start_dead_time are 0, as in j6_gen2 v3.
}

auto HeadlessEgoEntity::updateByControlCommand(double step_time) -> void
{
  if (not delay_model_) {
    delay_model_ = makeDelayModel(step_time);
    delay_model_step_time_ = step_time;
    // Start from the current status (and the steering angle of setEgoState, if it was called).
    seedDelayModel();
  } else if (step_time != delay_model_step_time_) {
    // The delay queues hold step_time-long slots, so any other step would shift the delays.
    THROW_SIMULATION_ERROR(
      "The delay vehicle model was built for a step time of ", delay_model_step_time_,
      " s but is stepped by ", step_time, " s");
  }

  // Input: [PEDAL_ACCX_DES, GEAR, SLOPE_ACCX, STEER_DES]. The gear is held at DRIVE and the road
  // slope is not fed, as the trajectory-tracking mode does.
  SimModelInterface & model = *delay_model_;
  Eigen::VectorXd input = Eigen::VectorXd::Zero(model.getDimU());
  input(0) = commanded_acceleration_;
  input(1) = autoware_vehicle_msgs::msg::GearCommand::DRIVE;
  input(3) = commanded_steering_angle_;
  model.setGear(autoware_vehicle_msgs::msg::GearCommand::DRIVE);
  model.setInput(input);
  model.update(step_time);
}

auto HeadlessEgoEntity::setControlCommand(double acceleration, double steering_angle) -> void
{
  if (not is_driven_by_control_command_) {
    THROW_SEMANTIC_ERROR(
      "setControlCommand needs vehicle_model_type DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER");
  }
  commanded_acceleration_ = acceleration;
  commanded_steering_angle_ = steering_angle;
}

auto HeadlessEgoEntity::setEgoState(
  double x, double y, double z, double yaw, double longitudinal_velocity,
  double longitudinal_acceleration, double steering_angle) -> void
{
  using math::geometry::convertEulerAngleToQuaternion;
  using math::geometry::operator*;

  if (not is_driven_by_control_command_) {
    THROW_SEMANTIC_ERROR(
      "setEgoState needs vehicle_model_type DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER");
  }
  // One entry for the initial state (e.g. the scenario's initial speed, which requestSpeedChange
  // only records for the ego) and for following a recording (the preroll). The status is written
  // at the current time; the next update integrates one step from it with the current command, so
  // a caller that follows a recording overwrites the state again after each step. The lateral
  // velocity is 0 and the yaw rate follows from the speed and the steering angle, as in the model.
  auto entity_status = static_cast<EntityStatus>(*status_);
  entity_status.pose.position.x = x;
  entity_status.pose.position.y = y;
  entity_status.pose.position.z = z;
  // The orientation is composed as onUpdate composes it, so that the status written here and the
  // one a step writes go through canonicalization (which replaces the pitch by the lane's and moves
  // the map yaw by up to about 1e-5 rad doing so) alike: a state set at standstill reads back the
  // same before and after a step. The model is seeded with this yaw, not with the status' yaw
  // after canonicalization.
  seed_relative_yaw_ = relativeYaw(yaw);
  geometry_msgs::msg::Vector3 rpy;
  rpy.z = *seed_relative_yaw_;
  entity_status.pose.orientation = initial_pose_.orientation * convertEulerAngleToQuaternion(rpy);
  entity_status.lanelet_pose_valid = false;
  entity_status.action_status.twist = geometry_msgs::msg::Twist();
  entity_status.action_status.twist.linear.x = longitudinal_velocity;
  entity_status.action_status.accel = geometry_msgs::msg::Accel();
  entity_status.action_status.accel.linear.x = longitudinal_acceleration;
  status_->set(
    entity_status, helper::getUniqueValues(getRouteLanelets()),
    getDefaultMatchingDistanceForLaneletPoseCalculation());
  seed_steering_angle_ = steering_angle;
  // Before the first update the model does not exist yet (its queues depend on the step time); it
  // is seeded from this status when it is built.
  if (delay_model_) {
    seedDelayModel();
    auto twist = status_->getTwist();
    twist.angular.z = static_cast<SimModelInterface &>(*delay_model_).getWz();
    status_->setTwist(twist);
  }
}

auto HeadlessEgoEntity::getSteeringAngle() const -> double
{
  // getSteer() reports the steer state divided back by the understeer ratio, as the vehicle
  // interface republishes it, so it is not state(4) when steer_us_comp is set.
  return delay_model_ ? static_cast<SimModelInterface &>(*delay_model_).getSteer()
                      : seed_steering_angle_;
}

auto HeadlessEgoEntity::getVehicleModelWheelBase() const -> double { return delay_model_wheel_base_; }

auto HeadlessEgoEntity::getTargetSpeed() const -> std::optional<double> { return target_speed_; }

auto HeadlessEgoEntity::setDiffusionTrajectory(
  const rclcpp::Time & stamp, const autoware_planning_msgs::msg::Trajectory & trajectory) -> void
{
  if (is_driven_by_control_command_) {
    THROW_SEMANTIC_ERROR(
      "setDiffusionTrajectory is not available while the ego is driven by control commands");
  }
  if (vehicle_model_) {
    vehicle_model_->setTrajectory(stamp, trajectory);
  }
}

auto HeadlessEgoEntity::setTurnIndicators(const autoware_vehicle_msgs::msg::TurnIndicatorsCommand & command)
  -> void
{
  turn_indicators_command_ = command;
}
}  // namespace entity
}  // namespace traffic_simulator
