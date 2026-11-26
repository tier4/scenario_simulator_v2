// Copyright 2025 TIER IV, Inc. All rights reserved.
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

#ifndef OPENSCENARIO_INTERPRETER__HEADLESS_BRIDGE_HPP_
#define OPENSCENARIO_INTERPRETER__HEADLESS_BRIDGE_HPP_

#ifdef SSV2_HEADLESS_EGO

// Exported (non-inline) bridge over SimulatorCore's private static `core`, compiled INSIDE
// libopenscenario_interpreter. The pybind facade (openscenario_python, a separate .so loaded by
// CPython with RTLD_LOCAL) must call these instead of the header-inline SimulatorCore statics:
// the inline statics would bind to the facade's own view of `core`, which is null because the
// Interpreter populates the copy that lives in this library.
//
// Per-entity truth is composed here (in-process, where `core` is valid) and returned in bulk as
// EntityState, so the facade never assembles state from many boundary calls — it only marshals the
// composed struct into Python objects.

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <cstdint>
#include <geometry_msgs/msg/accel.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <lanelet2_core/LaneletMap.h>
#include <optional>
#include <rclcpp/time.hpp>
#include <string>
#include <traffic_simulator_msgs/msg/bounding_box.hpp>
#include <vector>

namespace openscenario_interpreter
{
namespace headless
{
// One entity's ground truth, composed in-process. `turn_indicator` is populated only for the ego
// (type == 0); empty for other entities.
struct EntityState
{
  std::string name;
  std::uint8_t type;  // 0=EGO 1=VEHICLE 2=PEDESTRIAN 3=MISC_OBJECT
  // 0=UNKNOWN 1=CAR 2=TRUCK 3=BUS 4=TRAILER 5=MOTORCYCLE 6=BICYCLE 7=PEDESTRIAN. The bicycle
  // and motorcycle distinction lives here and not in `type`.
  std::uint8_t subtype;
  // Axle spacing from the entity's vehicle parameters; 0 for a non-vehicle. Composed here
  // because only this side can reach the parameters through the concrete entity.
  double wheel_base;
  std::string action;
  std::string turn_indicator;
  geometry_msgs::msg::Pose pose;
  geometry_msgs::msg::Twist twist;
  geometry_msgs::msg::Accel accel;
  traffic_simulator_msgs::msg::BoundingBox bounding_box;
};

// Composed state for a single entity / all spawned entities (ego + NPC truth for scoring).
auto entityState(const std::string & name) -> EntityState;
auto entityStates() -> std::vector<EntityState>;

auto simulationTime() -> double;

// The lanelet2 map file the interpreter resolved from RoadNetwork/LogicFile and loaded. Empty
// until the scenario is ACTIVE: the configuration that resolves and loads the map is built in
// on_activate, not on_configure. Lets a Python caller build its own map view from the file the
// simulator is actually running, rather than re-deriving it from the scenario.
auto lanelet2MapPath() -> std::string;

// In-process injection for the (single, "ego"-named) headless ego.
auto setEgoTrajectory(
  const std::string & ego_ref, const rclcpp::Time & stamp,
  const autoware_planning_msgs::msg::Trajectory & trajectory) -> void;
auto setEgoTurnIndicator(
  const std::string & ego_ref,
  const autoware_vehicle_msgs::msg::TurnIndicatorsCommand & command) -> void;
auto setEgoControlCommand(
  const std::string & ego_ref, double acceleration, double steering_angle) -> void;
// Overwrite the ego's kinematic state at the current simulation time, delay vehicle model included:
// the map pose (x, y, z [m], yaw [rad]), the longitudinal velocity [m/s] and acceleration [m/s^2],
// and the steering angle [rad] as the vehicle reports it. The next step integrates from this state
// with the current control command. Sets the scenario's initial speed before the first step, and
// makes the ego follow a recording when called after every step. Control-command mode only.
auto setEgoState(
  const std::string & ego_ref, double x, double y, double z, double yaw,
  double longitudinal_velocity, double longitudinal_acceleration, double steering_angle) -> void;
// The ego's steering angle [rad] from the delay vehicle model, as the vehicle reports it.
auto egoSteeringAngle(const std::string & ego_ref) -> double;
// The wheel base [m] the ego's delay vehicle model integrates with (global parameter wheel_base).
// EntityState::wheel_base is the scenario's axle spacing, which can differ.
auto egoVehicleModelWheelBase(const std::string & ego_ref) -> double;
// The ego's initial speed [m/s] from the scenario's Init (a SpeedAction records it for the ego
// without applying it), or nullopt when the scenario sets none. Pass it to setEgoState.
auto egoTargetSpeed(const std::string & ego_ref) -> std::optional<double>;

auto conventionalTrafficLightComposedState(std::int64_t lanelet_id) -> std::string;

// One bulb of a traffic-light group, in autoware_perception_msgs::msg::TrafficLightElement values.
struct TrafficLightElement
{
  std::uint8_t color;
  std::uint8_t shape;
  std::uint8_t status;
  float confidence;
};

// Keyed by the lanelet2 traffic-light regulatory element id -- the id a lanelet references, and the
// one Autoware publishes as TrafficLightGroup::traffic_light_group_id.
struct TrafficLightGroup
{
  std::int64_t id;
  std::vector<TrafficLightElement> elements;
};

// Every conventional light, grouped the way the simulator publishes them to Autoware perception.
auto conventionalTrafficLightGroups() -> std::vector<TrafficLightGroup>;

// The map the simulator is running, centerlines already overwritten by its loader.
auto laneletMap() -> lanelet::LaneletMapConstPtr;
}  // namespace headless
}  // namespace openscenario_interpreter

#endif  // SSV2_HEADLESS_EGO
#endif  // OPENSCENARIO_INTERPRETER__HEADLESS_BRIDGE_HPP_
