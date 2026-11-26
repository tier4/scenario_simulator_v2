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

#ifdef SSV2_HEADLESS_EGO

#include <autoware_perception_msgs/msg/traffic_light_element.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>
#include <openscenario_interpreter/simulator_core.hpp>
#include <simulation_interface/conversions.hpp>
#include <traffic_simulator/entity/ego_entity.hpp>
#include <traffic_simulator/entity/entity_base.hpp>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_wrapper.hpp>
#include <traffic_simulator/utils/lanelet_map.hpp>
#include <traffic_simulator_msgs/msg/entity_subtype.hpp>
#include <traffic_simulator_msgs/msg/entity_type.hpp>

namespace openscenario_interpreter
{
namespace headless
{
namespace
{
// The SimulatorCore passthroughs live as protected statics on NonStandardOperation, reachable only
// by derivation (the same seam the syntax elements use). This helper, compiled into
// libopenscenario_interpreter, gives the composing functions below access to the library's
// populated `core`.
struct Bridge : private SimulatorCore::NonStandardOperation, private SimulatorCore::ConditionEvaluation
{
  using SimulatorCore::NonStandardOperation::generateConventionalTrafficLightsUpdateRequest;
  using SimulatorCore::NonStandardOperation::getConventionalTrafficLightsComposedState;
  using SimulatorCore::NonStandardOperation::getEgoEntityRef;
  using SimulatorCore::NonStandardOperation::getEntityNamesHeadless;
  using SimulatorCore::NonStandardOperation::getEntityRef;
  // Reuse the existing scenario-time accessor (active()-guarded; returns NaN when inactive).
  using SimulatorCore::ConditionEvaluation::evaluateSimulationTime;
};

auto compose(const std::string & name) -> EntityState
{
  // One entity lookup; every field is read off this reference.
  const auto & entity = Bridge::getEntityRef(name);
  EntityState state;
  state.name = name;
  state.type = entity.getEntityType().type;
  state.subtype = entity.getEntitySubtype().value;
  state.wheel_base = 0.0;
  if (const auto vehicle = dynamic_cast<const traffic_simulator::entity::VehicleEntity *>(&entity)) {
    const auto & axles = vehicle->getParameters().axles;
    state.wheel_base = axles.front_axle.position_x - axles.rear_axle.position_x;
  }
  state.action = entity.getCurrentAction();
  state.pose = entity.getMapPose();
  state.twist = entity.getCurrentTwist();
  state.accel = entity.getCurrentAccel();
  state.bounding_box = entity.getBoundingBox();
  if (state.type == traffic_simulator_msgs::msg::EntityType::EGO) {
    state.turn_indicator = Bridge::getEgoEntityRef(name).getTurnIndicatorsCommandName();
  }
  return state;
}
}  // namespace

auto entityState(const std::string & name) -> EntityState { return compose(name); }

auto entityStates() -> std::vector<EntityState>
{
  std::vector<EntityState> states;
  for (const auto & name : Bridge::getEntityNamesHeadless()) {
    states.push_back(compose(name));
  }
  return states;
}

auto simulationTime() -> double { return Bridge::evaluateSimulationTime(); }

auto lanelet2MapPath() -> std::string { return traffic_simulator::lanelet_map::activatedMapPath(); }

auto setEgoTrajectory(
  const std::string & ego_ref, const rclcpp::Time & stamp,
  const autoware_planning_msgs::msg::Trajectory & trajectory) -> void
{
  Bridge::getEgoEntityRef(ego_ref).setDiffusionTrajectory(stamp, trajectory);
}

auto setEgoTurnIndicator(
  const std::string & ego_ref,
  const autoware_vehicle_msgs::msg::TurnIndicatorsCommand & command) -> void
{
  Bridge::getEgoEntityRef(ego_ref).setTurnIndicators(command);
}

auto setEgoControlCommand(
  const std::string & ego_ref, double acceleration, double steering_angle) -> void
{
  Bridge::getEgoEntityRef(ego_ref).setControlCommand(acceleration, steering_angle);
}

auto setEgoState(
  const std::string & ego_ref, double x, double y, double z, double yaw,
  double longitudinal_velocity, double longitudinal_acceleration, double steering_angle) -> void
{
  Bridge::getEgoEntityRef(ego_ref).setEgoState(
    x, y, z, yaw, longitudinal_velocity, longitudinal_acceleration, steering_angle);
}

auto egoSteeringAngle(const std::string & ego_ref) -> double
{
  return Bridge::getEgoEntityRef(ego_ref).getSteeringAngle();
}

auto egoVehicleModelWheelBase(const std::string & ego_ref) -> double
{
  return Bridge::getEgoEntityRef(ego_ref).getVehicleModelWheelBase();
}

auto egoTargetSpeed(const std::string & ego_ref) -> std::optional<double>
{
  return Bridge::getEgoEntityRef(ego_ref).getTargetSpeed();
}

auto conventionalTrafficLightComposedState(std::int64_t lanelet_id) -> std::string
{
  return Bridge::getConventionalTrafficLightsComposedState(static_cast<lanelet::Id>(lanelet_id));
}

auto conventionalTrafficLightGroups() -> std::vector<TrafficLightGroup>
{
  std::vector<TrafficLightGroup> groups;
  // Named, not iterated in place: a range-for keeps only states() alive, not the request.
  const auto request = Bridge::generateConventionalTrafficLightsUpdateRequest();
  for (const auto & light : request.states()) {
    if (light.traffic_light_status().empty()) {
      continue;
    }
    std::vector<TrafficLightElement> elements;
    for (const auto & bulb : light.traffic_light_status()) {
      autoware_perception_msgs::msg::TrafficLightElement message;
      simulation_interface::toMsg(bulb, message);
      elements.push_back({message.color, message.shape, message.status, message.confidence});
    }
    for (const auto & relation_id : light.relation_ids()) {
      groups.push_back({relation_id, elements});
    }
  }
  return groups;
}

auto laneletMap() -> lanelet::LaneletMapConstPtr
{
  return traffic_simulator::lanelet_wrapper::LaneletWrapper::map();
}
}  // namespace headless
}  // namespace openscenario_interpreter

#endif  // SSV2_HEADLESS_EGO
