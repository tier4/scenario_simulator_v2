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

#include "ego_adapter.hpp"

#include "param_io.hpp"

#include <get_parameter/get_parameter.hpp>
#include <openscenario_interpreter/headless_bridge.hpp>

#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>

#include <cmath>

namespace lockstep_runner
{
namespace headless = openscenario_interpreter::headless;

void declare_ego_parameters(const std::vector<std::string> & yaml_paths)
{
  auto & node = common::getParameterNode();
  for (const auto & path : yaml_paths) {
    for (const auto & [name, parameter] : load_param_map(path)) {
      if (node.has_parameter(name)) {
        node.set_parameter(parameter);
      } else {
        node.declare_parameter(name, parameter.get_parameter_value());
      }
    }
  }
}

EgoAdapter::EgoAdapter(std::string name, double wheel_base)
: name_(std::move(name)), wheel_base_(wheel_base)
{
}

void EgoAdapter::initialize(const EgoState &)
{
  // TODO(m1-ego): headless::setEgoState once the bridge has it.
}

void EgoAdapter::apply(const ControlCommand & command)
{
  headless::setEgoControlCommand(name_, command.acceleration, command.steering_angle);
}

void EgoAdapter::set_turn_indicator(std::uint8_t command)
{
  autoware_vehicle_msgs::msg::TurnIndicatorsCommand message;
  message.command = command;
  headless::setEgoTurnIndicator(name_, message);
}

EgoState EgoAdapter::read()
{
  const auto entity = headless::entityState(name_);
  EgoState state;
  state.x = entity.pose.position.x;
  state.y = entity.pose.position.y;
  state.z = entity.pose.position.z;
  const auto & q = entity.pose.orientation;
  state.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  state.longitudinal_velocity = entity.twist.linear.x;
  state.lateral_velocity = entity.twist.linear.y;
  state.yaw_rate = entity.twist.angular.z;
  state.longitudinal_acceleration = entity.accel.linear.x;
  // Stopgap until the bridge exposes the model's steering state: the kinematic steering angle of
  // the yaw rate, held while the ego is too slow for it to mean anything.
  constexpr double min_speed = 0.5;
  if (std::abs(state.longitudinal_velocity) >= min_speed) {
    last_steering_angle_ = std::atan(wheel_base_ * state.yaw_rate / state.longitudinal_velocity);
  }
  state.steering_angle = last_steering_angle_;
  return state;
}
}  // namespace lockstep_runner
