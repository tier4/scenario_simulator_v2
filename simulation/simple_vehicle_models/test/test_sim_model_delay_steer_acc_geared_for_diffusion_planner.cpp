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

#include <gtest/gtest.h>

#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <cmath>
#include <eigen3/Eigen/Core>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_for_diffusion_planner.hpp>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_wo_fall_guard.hpp>
#include <simple_vehicle_models/sim_model_interface.hpp>

using autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedForDiffusionPlanner;
using autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedWoFallGuard;
// SimModelInterface is declared outside any namespace.
using autoware_vehicle_msgs::msg::GearCommand;

namespace
{
// epalette_description's simulator_model.param.yaml (made for wo_fall_guard), stepped at 30 Hz.
constexpr double dt = 1.0 / 30.0;
constexpr double vel_lim = 50.0, steer_lim = 1.0, vel_rate_lim = 7.0, steer_rate_lim = 5.0;
constexpr double wheel_base = 3.25, acc_delay = 0.1, acc_tau = 0.05, steer_delay = 0.0,
                 steer_tau = 0.1;

auto makeForDiffusionPlanner(bool state_feedback_delay)
{
  SimModelDelaySteerAccGearedForDiffusionPlanner model(
    vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, dt, acc_delay, acc_tau,
    steer_delay, steer_tau, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, false);
  model.setStateFeedbackDelay(state_feedback_delay);
  return model;
}

auto makeWoFallGuard()
{
  return SimModelDelaySteerAccGearedWoFallGuard(
    vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, dt, acc_delay, acc_tau,
    steer_delay, steer_tau, 0.0, 0.0, 1.0, 1.0, 0.0);
}

// A command that changes every step: accel and steering in the controller's range.
auto command(int k) -> std::pair<double, double>
{
  return {1.5 * std::sin(0.37 * k) - 0.3, 0.2 * std::sin(0.11 * k)};
}

// The models' overrides are private: they are used through the interface, as the simulators do.
void step(SimModelInterface & model, int k)
{
  const auto [acc, steer] = command(k);
  Eigen::VectorXd input = Eigen::VectorXd::Zero(model.getDimU());
  input(0) = acc;
  input(1) = GearCommand::DRIVE;
  input(3) = steer;
  model.setGear(GearCommand::DRIVE);
  model.setInput(input);
  model.update(dt);
}

void seed(SimModelInterface & model)
{
  Eigen::VectorXd state = Eigen::VectorXd::Zero(model.getDimX());
  state(3) = 5.0;  // VX
  model.setState(state);
}
}  // namespace

// Without the state feedback delay the model is wo_fall_guard (no other term set, Euler).
TEST(SimModelDelaySteerAccGearedForDiffusionPlanner, InputOnlyDelayIsWoFallGuard)
{
  auto for_diffusion_planner = makeForDiffusionPlanner(false);
  auto wo_fall_guard = makeWoFallGuard();
  SimModelInterface & model = for_diffusion_planner;
  SimModelInterface & reference = wo_fall_guard;
  seed(model);
  seed(reference);
  for (int k = 0; k < 600; ++k) {
    step(model, k);
    step(reference, k);
    EXPECT_NEAR(model.getX(), reference.getX(), 1e-9) << "step " << k;
    EXPECT_NEAR(model.getY(), reference.getY(), 1e-9) << "step " << k;
    EXPECT_NEAR(model.getYaw(), reference.getYaw(), 1e-12) << "step " << k;
    EXPECT_NEAR(model.getVx(), reference.getVx(), 1e-12) << "step " << k;
    EXPECT_NEAR(model.getAx(), reference.getAx(), 1e-9) << "step " << k;
    EXPECT_NEAR(model.getSteer(), reference.getSteer(), 1e-12) << "step " << k;
  }
}

// These values are acc_delay / acc_time_constant = 2 > pi/2: with the full-RHS delay (the default)
// a constant command makes the acceleration oscillate up to the rate limit, without it it settles.
TEST(SimModelDelaySteerAccGearedForDiffusionPlanner, FullRhsDelayDivergesWithWoFallGuardValues)
{
  for (const bool delayed : {true, false}) {
    auto for_diffusion_planner = makeForDiffusionPlanner(delayed);
    SimModelInterface & model = for_diffusion_planner;
    seed(model);
    double largest = 0.0;
    for (int k = 0; k < 300; ++k) {
      Eigen::VectorXd input = Eigen::VectorXd::Zero(model.getDimU());
      input(0) = 0.5;
      input(1) = GearCommand::DRIVE;
      model.setGear(GearCommand::DRIVE);
      model.setInput(input);
      model.update(dt);
      if (k >= 150) largest = std::max(largest, std::abs(model.getAx()));
    }
    if (delayed) {
      EXPECT_GT(largest, 5.0);
    } else {
      EXPECT_NEAR(largest, 0.5, 1e-3);
    }
  }
}
