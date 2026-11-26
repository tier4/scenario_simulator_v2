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

// The control side after the trajectory follower, as psim runs it, called as functions:
//
//   controller -> VehicleCmdGate -> ego                    (/control/command/control_cmd)
//                     |   ^
//                     |   +-- emergency command <- MrmChain (emergency stop operator)
//                     v
//              ControlValidation -> /diagnostics -> MrmChain (diag graph -> mrm_handler)
//                                         ^
//              the selector's filters ----+  (MrmChain::report)
//
// Every function takes the time it runs at as an argument: `now` is ROS time in nanoseconds (the
// stamp axis, Timeline::ros_time of the tick). Nothing here reads a clock, spins or waits. Nodes that
// a component needs for its parameters or a clock are never spun and get `now` through the ROS time
// override.
//
// psim runs these on their own timers and callbacks; the runner chooses when to call them. psim's
// rates: the gate filters on every command it receives (the controller's, 33 Hz, and during an
// emergency stop also the operator's, 30 Hz), control_validator on every gate output, the diag
// aggregator at 10 Hz, mrm_handler at 10 Hz, the emergency stop operator at 30 Hz.

#ifndef LOCKSTEP_RUNNER__CONTROL_HPP_
#define LOCKSTEP_RUNNER__CONTROL_HPP_

#include "vehicle_cmd_filter.hpp"  // the copy in src/vendor (the installed library has no header)

#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_control_validator/msg/control_validator_status.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_cmd_gate/msg/is_filter_activated.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tier4_system_msgs/msg/diag_graph_status.hpp>
#include <tier4_system_msgs/msg/diag_graph_struct.hpp>
#include <tier4_system_msgs/msg/operation_mode_availability.hpp>

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace lanelet
{
class LaneletMap;
}

namespace lockstep_runner
{
using Nanoseconds = std::int64_t;
using autoware_control_msgs::msg::Control;
using autoware_planning_msgs::msg::Trajectory;
using autoware_vehicle_cmd_gate::msg::IsFilterActivated;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using MrmState = autoware_adapi_v1_msgs::msg::MrmState;
using OperationModeAvailability = tier4_system_msgs::msg::OperationModeAvailability;

// A node that is never spun, holding a component's parameters (the files, in order, as the launch
// hands them) and a clock set to `now` through the ROS time override. Takes no global arguments.
// `intra_process`: publishers and subscriptions on the node use rclcpp's intra-process delivery, which
// PredictedTrajectoryTap needs on the controller's node.
rclcpp::Node::SharedPtr make_component_node(
  const std::string & name, const std::vector<std::string> & param_files, Nanoseconds now,
  bool intra_process = false);

void set_component_node_time(rclcpp::Node & node, Nanoseconds now);

// --- vehicle_cmd_gate ------------------------------------------------------------------------------

struct GateParams
{
  autoware::vehicle_cmd_gate::VehicleCmdFilterParam nominal;
  autoware::vehicle_cmd_gate::VehicleCmdFilterParam on_transition;
  bool enable_cmd_limit_filter{true};
  bool use_emergency_handling{true};
  double stop_hold_acceleration{-1.5};
  double stop_check_duration{1.0};
};

// vehicle_cmd_gate.param.yaml (nominal.*, on_transition.*, the flags above) and the wheel base of
// vehicle_info.param.yaml, as VehicleCmdGate's constructor declares them.
GateParams read_gate_params(const std::string & gate_param_file, const std::string & vehicle_info_file);

// What the gate's subscriptions would hold when a command arrives.
struct GateInputs
{
  Control command;           // the selected input: the controller's command (gate mode AUTO)
  double velocity{0.0};      // /localization/kinematic_state twist.linear.x
  double acceleration{0.0};  // /localization/acceleration
  double steering{0.0};      // /vehicle/status/steering_status
  bool engaged{true};        // /autoware/engage
  // /control/vehicle_cmd_gate/operation_mode. psim: in_transition for ~0.24 s after the engage
  // (15.199-15.434 s in pedestrian_yield__2231_..._1), autoware_control_enabled throughout.
  bool in_transition{false};
  bool autoware_control_enabled{true};
  // MrmChain::is_system_emergency() and the emergency stop operator's latest command.
  bool system_emergency{false};
  Control emergency_command;
  // AD API pause (MotionPause::paused(), the gate's ~/service/set_pause): while paused the gate stops
  // the vehicle longitudinally (the whole command when not engaged). psim pauses after the ego has
  // stood for 1 s and resumes when the gate's input asks to move (see MotionPause).
  bool paused{false};
};

// VehicleCmdGate::publishControlCommands for one received command, with the limit filter of the copied
// VehicleCmdFilter (linked from libvehicle_cmd_gate_node.so). Kept: the engage check (longitudinal
// stop with stop_hold_acceleration), the system emergency switch to the emergency command, the
// AD API pause (GateInputs::paused; is_start_requested() for MotionPause), the nominal / on_transition
// filters, prev command from the actual state while Autoware does not control, the stop check, the
// input stamp kept on the output. Left out (none acts in psim's run): heartbeat timeouts of the MRM
// state and the external emergency stop (-2.5 m/s^2 commands; the MRM state always comes in time
// here), the external emergency stop service, the moderate_stop service, gate mode EXTERNAL, turn
// indicators / hazard / gear (the timer path).
class VehicleCmdGate
{
public:
  explicit VehicleCmdGate(const GateParams & params);

  // One command through the gate at `now`. The first call filters with dt = 0 (the node's getDt()),
  // which returns the previous command (seed it with seed() or call from before the handover).
  Control filter(Nanoseconds now, const GateInputs & in);

  // Sets the filter's previous command, as the gate does while Autoware does not control: the actual
  // steering, velocity and acceleration. Also starts dt from `now`.
  void seed(Nanoseconds now, double velocity, double acceleration, double steering);

  const IsFilterActivated & is_filter_activated() const { return is_filter_activated_; }
  // AdapiPauseInterface's is_start_requested after the last filter(): |velocity| > 1e-3 in the command
  // before the pause check (/control/vehicle_cmd_gate/is_start_requested).
  bool is_start_requested() const { return is_start_requested_; }
  // /control/command/control_cmd last published (prev_control_cmd_ of the node).
  const std::optional<Control> & last_output() const { return last_output_; }

private:
  // motion_utils::VehicleStopChecker on the velocities the gate is given, with explicit times.
  bool is_vehicle_stopped(Nanoseconds now, double duration) const;

  GateParams params_;
  autoware::vehicle_cmd_gate::VehicleCmdFilter filter_;
  autoware::vehicle_cmd_gate::VehicleCmdFilter filter_on_transition_;
  std::optional<Nanoseconds> prev_time_;
  std::deque<std::pair<Nanoseconds, double>> velocities_;  // newest first
  IsFilterActivated is_filter_activated_;
  bool is_start_requested_{false};
  std::optional<Control> last_output_;
};

// The AD API motion node (autoware_default_adapi_universe MotionNode, require_accept_start false,
// stop_check_duration 1.0 in psim): it pauses the gate when the ego has stood for stop_check_duration
// and nothing asks to move, and resumes it when the gate's input asks to move. The set_pause service it
// calls is answered at once here. Called as psim calls it:
// - observe(): every odometry (/localization/kinematic_state), with |twist.linear| (x, y and z, as
//   VehicleStopChecker squares them);
// - on_start_requested(): after each gate filter with VehicleCmdGate::is_start_requested(); the gate
//   publishes it only on change, so the state is evaluated only when it changes;
// - on_timer(): its 10 Hz timer.
// Whether a stop of about stop_check_duration pauses depends on where the timer ticks, which psim does
// not fix either.
class MotionPause
{
public:
  explicit MotionPause(double stop_check_duration = 1.0, bool require_accept_start = false);

  void observe(Nanoseconds now, double speed);
  bool on_start_requested(Nanoseconds now, bool is_start_requested);
  bool on_timer(Nanoseconds now);

  // The pause the gate holds (GateInputs::paused).
  bool paused() const { return paused_; }
  // autoware_adapi_v1_msgs MotionState: 0 UNKNOWN, 1 STOPPED, 2 STARTING, 3 MOVING (/api/motion/state).
  std::uint16_t motion_state() const;

private:
  enum class State { Unknown, Pausing, Paused, Starting, Resuming, Resumed, Moving };
  bool is_stopped(Nanoseconds now) const;
  bool update_state(Nanoseconds now);  // MotionNode::update_state

  double stop_check_duration_;
  bool require_accept_start_;
  State state_{State::Unknown};
  bool paused_{false};
  std::optional<bool> is_start_requested_;
  std::deque<std::pair<Nanoseconds, double>> speeds_;  // newest first
};

// --- MPC predicted trajectory ----------------------------------------------------------------------

// The MPC lateral controller publishes its predicted trajectory on "~/output/predicted_trajectory" of
// the node it is built on, and has no other way out (not in LateralOutput, the MPC object is private).
// This tap subscribes on the same node and reads what the publisher delivered during run():
// - intra-process (the node made with use_intra_process_comms, see make_component_node): the message
//   is in the subscription's buffer when publish() returns; take() runs the subscription's callback
//   itself. No DDS involved.
// - otherwise: rcl take from DDS, which happens to be synchronous in-process with Cyclone but is not
//   guaranteed to be.
// Either way take() checks that the stamp is the time the controller ran at, and throws otherwise.
class PredictedTrajectoryTap
{
public:
  explicit PredictedTrajectoryTap(rclcpp::Node & controller_node);

  // The trajectory published since the last take(), or nullopt if none was. Throws if a trajectory
  // was published with a stamp other than `expected_stamp` (MPC stamps it with its node's now()).
  std::optional<Trajectory> take(Nanoseconds expected_stamp);

  bool intra_process() const { return intra_process_; }

private:
  rclcpp::Subscription<Trajectory>::SharedPtr subscription_;
  std::optional<Trajectory> received_;
  bool intra_process_;
};

// --- control_validator -----------------------------------------------------------------------------

struct ControlValidationInputs
{
  Control control_cmd;                    // the gate's output
  std::optional<Trajectory> predicted;    // the latest MPC predicted trajectory (nullopt: never one)
  std::optional<Trajectory> reference;    // /planning/trajectory (nullopt: never one)
  nav_msgs::msg::Odometry kinematics;
  geometry_msgs::msg::AccelWithCovarianceStamped acceleration;
  // OperationModeState mode == AUTONOMOUS && is_autoware_control_enabled; validation is reset to
  // valid otherwise.
  bool autonomous_control_enabled{true};
};

// ControlValidator::on_control_cmd with the public validator classes of
// libautoware_control_validator_component, on a node that only holds the parameters
// (control_validator.param.yaml, vehicle_info.param.yaml) and the clock. Runs the validators that
// produce diagnostics: latency, lateral jerk ("steering_rate"), max distance deviation, uncrossable
// bound departure (needs set_lanelet_map), acceleration, velocity (rolling back, over velocity),
// overrun, yaw. Left out: the collision validator and the hazard warning (HazardAlert only, no
// diagnostic). In the e2e graph, rolling_back, max_distance_deviation, yaw_deviation and
// uncrossable_bound_departure lead to an MRM; acceleration_error does not.
class ControlValidation
{
public:
  ControlValidation(const std::vector<std::string> & param_files, Nanoseconds now);
  ~ControlValidation();

  // The map the boundary departure check uses (the node's /map/vector_map callback). Until set, that
  // check is skipped, as the node does.
  void set_lanelet_map(std::shared_ptr<lanelet::LaneletMap> map);

  // One on_control_cmd at `now`. Returns false when the node would wait (no predicted or reference
  // trajectory yet, or a reference shorter than 2 points) and leaves the status as it was.
  bool validate(Nanoseconds now, const ControlValidationInputs & in);

  // The node's diagnostic_updater tasks, named as /diagnostics carries them
  // ("control_validator: control_validation_rolling_back", ...), with the levels of set_status().
  DiagnosticArray diagnostics(Nanoseconds now) const;

  // /control/control_validator/validation_status as the node publishes it after a validation.
  const autoware_control_validator::msg::ControlValidatorStatus & status() const;

  // ControlValidatorStatus fields that the diagnostics read.
  bool is_valid_max_distance_deviation() const;
  bool is_rolling_back() const;
  bool is_valid_yaw() const;
  bool is_valid_acc() const;
  bool will_cross_uncrossable_bound() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// --- MRM: diag graph -> mrm_handler -> emergency stop operator ---------------------------------------

struct MrmConfig
{
  std::string graph_file;            // config/system/tier4_diagnostics/autoware-main-e2e.yaml
  std::string aggregator_param_file; // config/system/diagnostic_graph_aggregator/diagnostic_graph_aggregator.param.yaml
  std::string converter_param_file;  // config/system/command_mode/converter.param.yaml
  std::string mrm_handler_param_file;            // config/system/mrm_handler/mrm_handler.param.yaml
  std::string emergency_stop_operator_param_file;  // config/system/mrm_emergency_stop_operator/...
};

// MrmConfig with psim's files under the autoware_launch config directory.
MrmConfig psim_mrm_config(const std::string & autoware_launch_config_dir);

// The system side of an MRM, as psim runs it with the e2e graph:
// - diag graph: autoware_diagnostic_graph_aggregator's own Graph (libautoware_diagnostic_graph_aggregator
//   with the copied header) loads the graph file. Leaves the runner reports keep their level, timeout
//   (3 s to STALE) and hysteresis; every leaf the runner does not report is held OK, as the dummy diag
//   publisher and the nodes the runner does not run (topic state monitors and other wall-clock
//   monitors included) keep them in psim. The first update_graph feeds the held leaves for the 12 s
//   before it, as psim's aggregator has run since the launch (sensing leaves have hysteresis up to
//   10 s and would be STALE otherwise). The command mode mappings and the converter turn node
//   levels into OperationModeAvailability (available = level OK).
// - mrm_handler: its state machine (autoware_mrm_handler), with the MRM operators answering at once.
//   With is_mrm_recoverable not read by this mrm_handler and use_emergency_holding false, an MRM ends
//   (state NORMAL) at the first handler tick at which the current operation mode is available again.
//   comfortable_stop is never available in the e2e graph (/planning/dp_comfortable_stop_blocked), so
//   the behavior is always EMERGENCY_STOP. A comfortable stop or pull over, if a graph allowed one, is
//   reported in the state but has no operator here.
// - emergency stop operator: autoware_mrm_emergency_stop_operator. While not operating it holds the
//   gate's output; while operating it ramps the acceleration from there by target_jerk to
//   target_acceleration, integrates the velocity, and keeps the lateral command (the steering stays at
//   the last command before the MRM). The gate filters it again (about -5 m/s^2, jerk 5 below 20 m/s).
// Left out: timeouts that monitor delivery (operation mode availability 0.5 s, service calls).
class MrmChain
{
public:
  explicit MrmChain(const MrmConfig & config);
  ~MrmChain();

  // Diagnostics as they reach /diagnostics: control_validator's, the selector's filters'
  // ("trajectory_selector_node: trajectory_feasibility_filter_high_caution", ... including the shadow
  // collision check), anything named as a leaf of the graph. The array's header.stamp should be `now`
  // (the graph ignores arrays older than 1 s). A name reported once is no longer held OK.
  void report(Nanoseconds now, const DiagnosticArray & diagnostics);

  // The aggregator's timer (10 Hz in psim): graph levels and the availability.
  void update_graph(Nanoseconds now);

  // mrm_handler's timer (10 Hz in psim). operation_mode: OperationModeState::mode (AUTONOMOUS after the
  // engage); control_mode_autonomous: /vehicle/status/control_mode is AUTONOMOUS; velocity: the ego's
  // longitudinal velocity (|v| < 0.001 is stopped).
  void update_handler(
    Nanoseconds now, std::uint8_t operation_mode, bool control_mode_autonomous, double velocity);

  // The emergency stop operator: the gate's output (/control/command/control_cmd), and its timer
  // (30 Hz in psim), which returns /system/emergency/control_cmd.
  void on_gate_output(const Control & gate_output);
  Control update_operator(Nanoseconds now);

  // What the gate's onMrmState derives: MRM operating, succeeded or failed with EMERGENCY_STOP.
  bool is_system_emergency() const;

  // /system/fail_safe/mrm_state (= /api/fail_safe/mrm_state), stamped at the last handler tick.
  const MrmState & mrm_state() const { return mrm_state_; }
  const OperationModeAvailability & availability() const { return availability_; }
  bool emergency_stop_operating() const { return operator_operating_; }

  // /diagnostics_graph/struct and /diagnostics_graph/status of the aggregator.
  tier4_system_msgs::msg::DiagGraphStruct graph_struct(Nanoseconds now) const;
  tier4_system_msgs::msg::DiagGraphStatus graph_status(Nanoseconds now) const;
  // The level of a graph node by path (e.g. "/autoware/modes/autonomous").
  std::uint8_t node_level(const std::string & path) const;

private:
  struct Graph;
  std::unique_ptr<Graph> graph_;
  OperationModeAvailability availability_;
  bool availability_received_{false};

  // mrm_handler
  bool use_comfortable_stop_{false};
  bool use_pull_over_{false};
  MrmState mrm_state_;

  // emergency stop operator
  double target_acceleration_{-6.0};
  double target_jerk_{-20.0};
  bool operator_operating_{false};
  bool operator_prev_received_{false};
  Control operator_prev_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__CONTROL_HPP_
