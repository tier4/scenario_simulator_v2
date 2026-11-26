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

// The only place the runner touches the headless ego: what it reads of it, what it commands, and
// the parameters its vehicle model is built from. Everything else in the runner sees EgoState and
// ControlCommand (seams.hpp).

#ifndef LOCKSTEP_RUNNER__EGO_ADAPTER_HPP_
#define LOCKSTEP_RUNNER__EGO_ADAPTER_HPP_

#include <lockstep_runner/seams.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace lockstep_runner
{
// Declares the parameters of these YAML files on SSv2's process-wide parameter node
// (common::getParameterNode()), which the headless ego reads its vehicle model from. Called before
// the scenario spawns the ego. This replaces passing them as global ROS arguments, which every
// node of the process would receive as overrides.
void declare_ego_parameters(const std::vector<std::string> & yaml_paths);

class EgoAdapter
{
public:
  explicit EgoAdapter(std::string name);

  // Overwrites the ego's state, its vehicle model included: the start (the xosc's initial speed)
  // and, step by step, a recording to follow. The next step integrates from this state.
  void initialize(const EgoState & state);

  // The speed the xosc's Init gives the ego, which the headless ego does not take by itself.
  std::optional<double> target_speed() const;

  // The wheel base the ego's vehicle model integrates with.
  double vehicle_model_wheel_base() const;

  // The command the vehicle model integrates over the next step.
  void apply(const ControlCommand & command);

  // TurnIndicatorsCommand::command, as the ego echoes it back in its status.
  void set_turn_indicator(std::uint8_t command);

  // The ego after the last step.
  EgoState read();

private:
  std::string name_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__EGO_ADAPTER_HPP_
