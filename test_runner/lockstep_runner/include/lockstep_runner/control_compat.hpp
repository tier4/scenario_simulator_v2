// Copyright 2026 TIER IV, Inc.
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

// The MPC lateral and PID longitudinal controllers of one trajectory follower, driven the way the
// trajectory follower node drives them, whichever API the underlay has.
//
// Earlier underlay (LR_CTRL_INTERFACE 0): both derive from LateralControllerBase / LongitudinalControllerBase.
//   isReady(input) on both; lateral.run(input); longitudinal.run(input); then each gets the other's sync data.
// Later underlay (LR_CTRL_INTERFACE 1): they derive from LateralControllerInterface /
//   LongitudinalControllerInterface; there is no isReady() or sync(). run(input, stamp) returns tl::expected (an
//   error is "not ready", as the follower node skips that cycle). The longitudinal controller takes the lateral
//   sync data of the PREVIOUS cycle, kept even when the longitudinal run fails (TrajectoryFollower::run does the
//   same). The MPC controller no longer publishes its predicted trajectory (the follower node does, from the
//   result), so it is published here on the node's "~/output/predicted_trajectory", where it used to appear and
//   where PredictedTrajectoryTap listens.
//
// One cycle's outputs have the same shape in both: tf::LateralOutput and tf::LongitudinalOutput.

#ifndef LOCKSTEP_RUNNER__CONTROL_COMPAT_HPP_
#define LOCKSTEP_RUNNER__CONTROL_COMPAT_HPP_

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>

#include "lockstep_runner/pid_compat.hpp"
#include "lockstep_runner/ros_compat.hpp"

#ifdef LR_CTRL_INTERFACE
#include <autoware/mpc_lateral_controller/mpc_lateral_controller_node.hpp>
#include <autoware/trajectory_follower_base/lateral_controller_interface.hpp>
#include <autoware/trajectory_follower_base/longitudinal_controller_interface.hpp>
#else
#include <autoware/mpc_lateral_controller/mpc_lateral_controller.hpp>
#include <autoware/trajectory_follower_base/lateral_controller_base.hpp>
#include <autoware/trajectory_follower_base/longitudinal_controller_base.hpp>
#endif

namespace lockstep_runner::compat
{
namespace tf = ::autoware::motion::control::trajectory_follower;

#ifdef LR_CTRL_INTERFACE
using LateralController = tf::LateralControllerInterface;
using LongitudinalController = tf::LongitudinalControllerInterface;
using MpcLateral = ::autoware::motion::control::mpc_lateral_controller::MpcLateralControllerNode;
#else
using LateralController = tf::LateralControllerBase;
using LongitudinalController = tf::LongitudinalControllerBase;
using MpcLateral = ::autoware::motion::control::mpc_lateral_controller::MpcLateralController;
#endif

struct ControlOutputs
{
  tf::LateralOutput lateral;
  tf::LongitudinalOutput longitudinal;
};

class ControlPair
{
public:
  // Builds both controllers on `node` (its parameters declared as the follower node does).
  explicit ControlPair(rclcpp::Node & node)
  {
    const auto diagnostics = make_updater(node);
    lateral_ = std::make_shared<MpcLateral>(for_control(node), diagnostics);
    longitudinal_ = std::make_shared<PidLongitudinal>(for_control(node), diagnostics);
#ifdef LR_CTRL_INTERFACE
    predicted_trajectory_publisher_ =
      node.create_publisher<autoware_planning_msgs::msg::Trajectory>("~/output/predicted_trajectory", 1);
#endif
  }

  // One control cycle at `stamp` (what the controllers stamp their commands with, the node's time).
  // nullopt: a controller was not ready; `why` (if given) says which.
  std::optional<ControlOutputs> run(
    const tf::InputData & input, const rclcpp::Time & stamp, std::string * why = nullptr)
  {
#ifdef LR_CTRL_INTERFACE
    const auto lateral = lateral_->run(input, stamp);
    if (!lateral) {
      if (why) *why = "lateral: " + lateral.error();
      return std::nullopt;
    }
    if (lateral->predicted_trajectory) {
      predicted_trajectory_publisher_->publish(*lateral->predicted_trajectory);
    }
    const auto longitudinal = longitudinal_->run(input, stamp, previous_lateral_sync_data_);
    previous_lateral_sync_data_ = lateral->sync_data;
    if (!longitudinal) {
      if (why) *why = "longitudinal: " + longitudinal.error();
      return std::nullopt;
    }
    return ControlOutputs{*lateral, *longitudinal};
#else
    (void)stamp;
    if (!lateral_->isReady(input)) {
      if (why) *why = "lateral: not ready";
      return std::nullopt;
    }
    if (!longitudinal_->isReady(input)) {
      if (why) *why = "longitudinal: not ready";
      return std::nullopt;
    }
    auto lateral = lateral_->run(input);
    auto longitudinal = longitudinal_->run(input);
    longitudinal_->sync(lateral.sync_data);
    lateral_->sync(longitudinal.sync_data);
    return ControlOutputs{std::move(lateral), std::move(longitudinal)};
#endif
  }

private:
  std::shared_ptr<LateralController> lateral_;
  std::shared_ptr<LongitudinalController> longitudinal_;
#ifdef LR_CTRL_INTERFACE
  tf::LateralSyncData previous_lateral_sync_data_;
  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr predicted_trajectory_publisher_;
#endif
};
}  // namespace lockstep_runner::compat

#endif  // LOCKSTEP_RUNNER__CONTROL_COMPAT_HPP_
