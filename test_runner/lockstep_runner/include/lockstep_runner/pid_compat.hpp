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

// The PID longitudinal controller the trajectory follower node builds, whichever API the underlay has.
//
// A later Autoware split PidLongitudinalController in two: the core (PidLongitudinalController) now takes a
// PidLongitudinalControllerConfig, has no rclcpp::Node and no LongitudinalControllerBase, and the class that
// took the node, declared the parameters and derives from LongitudinalControllerBase became
// PidLongitudinalControllerNode (same constructor arguments as the old class). The runner wants the second
// one in both: it is what controller_node.cpp builds, so isReady()/run()/sync() and the parameters are the
// ones the vehicle runs. The node header is the marker of the later API (the earlier install has none).

#ifndef LOCKSTEP_RUNNER__PID_COMPAT_HPP_
#define LOCKSTEP_RUNNER__PID_COMPAT_HPP_

#if __has_include(<autoware/pid_longitudinal_controller/pid_longitudinal_controller_node.hpp>)
#include <autoware/pid_longitudinal_controller/pid_longitudinal_controller_node.hpp>
#define LR_PID_CONTROLLER_NODE_CLASS PidLongitudinalControllerNode
#else
#include <autoware/pid_longitudinal_controller/pid_longitudinal_controller.hpp>
#define LR_PID_CONTROLLER_NODE_CLASS PidLongitudinalController
#endif

namespace lockstep_runner::compat
{
using PidLongitudinal = ::autoware::motion::control::pid_longitudinal_controller::LR_PID_CONTROLLER_NODE_CLASS;
}  // namespace lockstep_runner::compat

#undef LR_PID_CONTROLLER_NODE_CLASS

#endif  // LOCKSTEP_RUNNER__PID_COMPAT_HPP_
