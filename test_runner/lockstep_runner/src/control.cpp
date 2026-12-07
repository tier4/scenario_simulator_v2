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

// vehicle_cmd_gate, the MPC predicted trajectory tap and control_validator (see control.hpp). The
// MRM side is in control_mrm.cpp.

#include "lockstep_runner/control.hpp"
#include "lockstep_runner/ros_compat.hpp"

#include <autoware/control_validator/control_validator.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lockstep_runner
{
rclcpp::Node::SharedPtr make_component_node(
  const std::string & name, const std::vector<std::string> & param_files, Nanoseconds now,
  bool intra_process)
{
  std::vector<std::string> arguments{"--ros-args"};
  for (const auto & file : param_files) {
    if (!std::filesystem::is_regular_file(file)) {
      throw std::runtime_error("no parameter file " + file);
    }
    arguments.push_back("--params-file");
    arguments.push_back(file);
  }
  rclcpp::NodeOptions options;
  options.arguments(arguments);
  options.use_global_arguments(false);
  options.use_intra_process_comms(intra_process);
  auto node = compat::make_node(name, options);
  if (rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()) != RCL_RET_OK) {
    throw std::runtime_error("failed to override the clock of " + name);
  }
  set_component_node_time(*node, now);
  return node;
}

void set_component_node_time(rclcpp::Node & node, Nanoseconds now)
{
  if (rcl_set_ros_time_override(node.get_clock()->get_clock_handle(), now) != RCL_RET_OK) {
    throw std::runtime_error(std::string("failed to set the clock of ") + node.get_name());
  }
}

namespace
{
double seconds(Nanoseconds ns) { return static_cast<double>(ns) * 1e-9; }

builtin_interfaces::msg::Time to_stamp(Nanoseconds ns) { return rclcpp::Time(ns, RCL_ROS_TIME); }

const rclcpp::ParameterValue & override_of(
  const std::map<std::string, rclcpp::ParameterValue> & overrides, const std::string & name,
  const std::string & file)
{
  const auto it = overrides.find(name);
  if (it == overrides.end()) {
    throw std::runtime_error("missing parameter " + name + " in " + file);
  }
  return it->second;
}
}  // namespace

// --- vehicle_cmd_gate ------------------------------------------------------------------------------

GateParams read_gate_params(const std::string & gate_param_file, const std::string & vehicle_info_file)
{
  // The files are parsed by rcl as the node would get them; the node is only a parser here.
  const auto node =
    make_component_node("vehicle_cmd_gate", {gate_param_file, vehicle_info_file}, 0);
  const auto & overrides = node->get_node_parameters_interface()->get_parameter_overrides();
  const auto files = gate_param_file + " / " + vehicle_info_file;
  const auto get_double = [&](const std::string & name) {
    return override_of(overrides, name, files).get<double>();
  };
  const auto get_array = [&](const std::string & name) {
    return override_of(overrides, name, files).get<std::vector<double>>();
  };
  const double wheel_base = get_double("wheel_base");
  const auto filter_param = [&](const std::string & prefix) {
    autoware::vehicle_cmd_gate::VehicleCmdFilterParam p;
    p.wheel_base = wheel_base;
    p.vel_lim = get_double(prefix + ".vel_lim");
    p.reference_speed_points = get_array(prefix + ".reference_speed_points");
    p.steer_cmd_lim = get_array(prefix + ".steer_cmd_lim");
    p.lon_acc_lim_for_lon_vel = get_array(prefix + ".lon_acc_lim_for_lon_vel");
    p.lon_jerk_lim_for_lon_acc = get_array(prefix + ".lon_jerk_lim_for_lon_acc");
    p.lat_acc_lim_for_steer_cmd = get_array(prefix + ".lat_acc_lim_for_steer_cmd");
    p.lat_jerk_lim_for_steer_cmd = get_array(prefix + ".lat_jerk_lim_for_steer_cmd");
    p.steer_cmd_diff_lim_from_current_steer =
      get_array(prefix + ".steer_cmd_diff_lim_from_current_steer");
    p.steer_rate_lim_for_steer_cmd = get_array(prefix + ".steer_rate_lim_for_steer_cmd");
    p.lat_jerk_lim_for_steer_rate = get_double(prefix + ".lat_jerk_lim_for_steer_rate");
    return p;
  };
  GateParams params;
  params.nominal = filter_param("nominal");
  params.on_transition = filter_param("on_transition");
  params.enable_cmd_limit_filter =
    override_of(overrides, "enable_cmd_limit_filter", files).get<bool>();
  params.use_emergency_handling = override_of(overrides, "use_emergency_handling", files).get<bool>();
  params.stop_hold_acceleration = get_double("stop_hold_acceleration");
  params.stop_check_duration = get_double("stop_check_duration");
  return params;
}

VehicleCmdGate::VehicleCmdGate(const GateParams & params) : params_(params)
{
  // setParam exits the process on a size mismatch, as the node does.
  filter_.setParam(params.nominal);
  filter_on_transition_.setParam(params.on_transition);
}

void VehicleCmdGate::seed(Nanoseconds now, double velocity, double acceleration, double steering)
{
  Control status;
  status.stamp = status.lateral.stamp = status.longitudinal.stamp = to_stamp(now);
  status.lateral.steering_tire_angle = static_cast<float>(steering);
  status.lateral.steering_tire_rotation_rate = 0.0f;
  status.longitudinal.velocity = static_cast<float>(velocity);
  status.longitudinal.acceleration = static_cast<float>(acceleration);
  filter_.setPrevCmd(status);
  filter_on_transition_.setPrevCmd(status);
  prev_time_ = now;
}

bool VehicleCmdGate::is_vehicle_stopped(Nanoseconds now, double duration) const
{
  // VehicleStopCheckerBase::isVehicleStopped
  if (velocities_.empty()) {
    return false;
  }
  if (seconds(now - velocities_.back().first) < duration) {
    return false;
  }
  constexpr double stop_velocity = 1e-3;
  for (const auto & [stamp, velocity] : velocities_) {
    if (stop_velocity * stop_velocity <= velocity * velocity) {
      return false;
    }
    if (seconds(now - stamp) >= duration) {
      break;
    }
  }
  return true;
}

Control VehicleCmdGate::filter(Nanoseconds now, const GateInputs & in)
{
  // VehicleStopChecker::onOdom (buffer of 10 s).
  velocities_.emplace_front(now, in.velocity);
  while (!velocities_.empty() && seconds(now - velocities_.back().first) > 10.0) {
    velocities_.pop_back();
  }

  // publishControlCommands
  Control filtered = in.command;
  if (params_.use_emergency_handling && in.system_emergency) {
    filtered = in.emergency_command;
  }
  if (!in.engaged) {
    // createLongitudinalStopControlCmd
    filtered.longitudinal = autoware_control_msgs::msg::Longitudinal();
    filtered.longitudinal.stamp = to_stamp(now);
    filtered.longitudinal.velocity = 0.0f;
    filtered.longitudinal.acceleration = static_cast<float>(params_.stop_hold_acceleration);
  }
  // AdapiPauseInterface: the start request is read before the pause check.
  is_start_requested_ = 1e-3 < std::abs(filtered.longitudinal.velocity);
  if (in.paused) {
    if (in.engaged) {
      filtered.longitudinal = autoware_control_msgs::msg::Longitudinal();
      filtered.longitudinal.stamp = to_stamp(now);
      filtered.longitudinal.velocity = 0.0f;
      filtered.longitudinal.acceleration = static_cast<float>(params_.stop_hold_acceleration);
    } else {
      // createStopControlCmd, with the input stamp
      Control stop;
      stop.stamp = in.command.stamp;
      stop.lateral.stamp = stop.longitudinal.stamp = to_stamp(now);
      stop.lateral.steering_tire_angle = static_cast<float>(in.steering);
      stop.lateral.steering_tire_rotation_rate = 0.0f;
      stop.longitudinal.velocity = 0.0f;
      stop.longitudinal.acceleration = static_cast<float>(params_.stop_hold_acceleration);
      filtered = stop;
    }
  }

  if (params_.enable_cmd_limit_filter) {
    // filterControlCommand
    Control out = filtered;
    double dt = 0.0;  // getDt(): 0 on the first call
    if (prev_time_) {
      dt = seconds(now - *prev_time_);
    }
    prev_time_ = now;

    Control status;  // getActualStatusAsCommand
    status.stamp = status.lateral.stamp = status.longitudinal.stamp = to_stamp(now);
    status.lateral.steering_tire_angle = static_cast<float>(in.steering);
    status.lateral.steering_tire_rotation_rate = 0.0f;
    status.longitudinal.velocity = static_cast<float>(in.velocity);
    status.longitudinal.acceleration = static_cast<float>(in.acceleration);
    const bool ego_is_stopped = is_vehicle_stopped(now, params_.stop_check_duration);

    filter_.setCurrentSpeed(in.velocity);
    filter_on_transition_.setCurrentSpeed(in.velocity);
    if (in.in_transition) {
      filter_on_transition_.filterAll(dt, in.steering, out, is_filter_activated_);
    } else {
      filter_.filterAll(dt, in.steering, out, is_filter_activated_);
    }
    auto prev_values = in.autoware_control_enabled ? out : status;
    if (ego_is_stopped) {
      prev_values.longitudinal = out.longitudinal;
    }
    filter_.setPrevCmd(prev_values);
    filter_on_transition_.setPrevCmd(prev_values);
    is_filter_activated_.stamp = to_stamp(now);

    filtered = out;
    filtered.stamp = in.command.stamp;
  }
  last_output_ = filtered;
  return filtered;
}

MotionPause::MotionPause(double stop_check_duration, bool require_accept_start)
: stop_check_duration_(stop_check_duration), require_accept_start_(require_accept_start)
{
}

bool MotionPause::is_stopped(Nanoseconds now) const
{
  // VehicleStopCheckerBase::isVehicleStopped
  if (speeds_.empty() || seconds(now - speeds_.back().first) < stop_check_duration_) {
    return false;
  }
  for (const auto & [stamp, speed] : speeds_) {
    if (1e-3 * 1e-3 <= speed * speed) return false;
    if (seconds(now - stamp) >= stop_check_duration_) break;
  }
  return true;
}

void MotionPause::observe(Nanoseconds now, double speed)
{
  // VehicleStopChecker::onOdom (buffer of 10 s)
  speeds_.emplace_front(now, speed);
  while (!speeds_.empty() && seconds(now - speeds_.back().first) > 10.0) {
    speeds_.pop_back();
  }
}

bool MotionPause::on_start_requested(Nanoseconds now, bool is_start_requested)
{
  // The gate publishes is_start_requested on change only; MotionNode::on_is_start_requested.
  if (is_start_requested_ && *is_start_requested_ == is_start_requested) {
    return paused_;
  }
  is_start_requested_ = is_start_requested;
  return update_state(now);
}

bool MotionPause::on_timer(Nanoseconds now) { return update_state(now); }

bool MotionPause::update_state(Nanoseconds now)
{
  if (!is_start_requested_) {
    return paused_;
  }
  const bool start = *is_start_requested_;
  const auto next = [&] {
    if (paused_) {
      if (!start) return State::Paused;
      return require_accept_start_ ? State::Starting : State::Resuming;
    }
    if (!is_stopped(now)) return State::Moving;
    return start ? State::Resumed : State::Pausing;
  }();
  if (state_ == State::Pausing && next != State::Paused && next != State::Starting && next != State::Resuming) {
    return paused_;
  }
  if (state_ == State::Resuming && next == State::Starting) {
    return paused_;
  }
  state_ = next;
  // update_pause: the gate's set_pause service, answered at once.
  if (state_ == State::Pausing) paused_ = true;
  if (state_ == State::Resuming) paused_ = false;
  return paused_;
}

std::uint16_t MotionPause::motion_state() const
{
  switch (state_) {
    case State::Pausing:
    case State::Paused:
      return 1;
    case State::Starting:
      return 2;
    case State::Resuming:
    case State::Resumed:
    case State::Moving:
      return 3;
    default:
      return 0;
  }
}

// --- MPC predicted trajectory ----------------------------------------------------------------------

PredictedTrajectoryTap::PredictedTrajectoryTap(rclcpp::Node & controller_node)
: intra_process_(controller_node.get_node_options().use_intra_process_comms())
{
  // The MPC publisher's topic and QoS (depth 1, volatile), on the same node so "~" resolves alike.
  subscription_ = controller_node.create_subscription<Trajectory>(
    "~/output/predicted_trajectory", rclcpp::QoS(1),
    [this](Trajectory::ConstSharedPtr msg) { received_ = *msg; });
}

std::optional<Trajectory> PredictedTrajectoryTap::take(Nanoseconds expected_stamp)
{
  if (intra_process_) {
    // The intra-process manager put the message into this buffer inside publish(); execute() runs
    // the callback above on this thread.
    const auto waitable = subscription_->get_intra_process_waitable();
    if (!waitable) {
      throw std::runtime_error("predicted trajectory tap: the subscription has no intra-process buffer");
    }
    while (waitable->is_ready(nullptr)) {
      auto data = waitable->take_data();
      waitable->execute(data);
    }
  } else {
    Trajectory message;
    rclcpp::MessageInfo info;
    while (subscription_->take(message, info)) {
      received_ = message;
    }
  }
  auto taken = std::move(received_);
  received_.reset();
  if (taken && rclcpp::Time(taken->header.stamp).nanoseconds() != expected_stamp) {
    throw std::runtime_error(
      "predicted trajectory tap: stamp " + std::to_string(rclcpp::Time(taken->header.stamp).nanoseconds()) +
      " is not the controller's time " + std::to_string(expected_stamp));
  }
  return taken;
}

// --- control_validator -----------------------------------------------------------------------------

namespace cv = autoware::control_validator;

struct ControlValidation::Impl
{
#ifdef LR_CV_NODE_PARAMS
  // The validators of that control_validator declare their own parameters on the node (in this
  // order, as the node constructs them after setup_parameters).
  explicit Impl(rclcpp::Node::SharedPtr node_)
  : node(std::move(node_)),
    diag_error_count_threshold(node->declare_parameter<int64_t>("diag_error_count_threshold")),
    vehicle_info(autoware::vehicle_info_utils::VehicleInfoUtils(*node).getVehicleInfo()),
    latency(*node),
    lateral_jerk(*node),
    trajectory(*node),
    acceleration(*node),
    velocity(*node),
    overrun(*node),
    yaw(*node)
  {
    reset_to_valid(status);
  }
#else
  explicit Impl(rclcpp::Node::SharedPtr node_)
  : node(std::move(node_)),
    listener(node->get_node_parameters_interface()),
    params(listener.get_params()),
    diag_error_count_threshold(params.diag_error_count_threshold),
    vehicle_info(autoware::vehicle_info_utils::VehicleInfoUtils(*node).getVehicleInfo()),
    latency(params),
    lateral_jerk(node->get_logger(), params),
    trajectory(params),
    acceleration(params),
    velocity(params),
    overrun(params),
    yaw(params)
#ifdef LR_CV_BOUNDARY
    ,
    boundary(node->get_logger(), params)
#endif
  {
    reset_to_valid(status);
  }
#endif

  // ControlValidator::validation_filtering
  static void reset_to_valid(cv::ControlValidatorStatus & res)
  {
    res.is_valid_max_distance_deviation = true;
    res.is_valid_acc = true;
    res.is_rolling_back = false;
    res.is_over_velocity = false;
    res.is_valid_lateral_jerk = true;
    res.has_overrun_stop_point = false;
    res.will_overrun_stop_point = false;
    res.is_valid_latency = true;
    res.is_valid_yaw = true;
    res.is_warn_yaw = false;
#ifdef LR_CV_BOUNDARY
    res.will_cross_uncrossable_bound = false;
#endif
  }

  // ControlValidator::is_all_valid
  static bool is_all_valid(const cv::ControlValidatorStatus & s)
  {
    return s.is_valid_lateral_jerk && s.is_valid_max_distance_deviation && s.is_valid_acc &&
           !s.is_rolling_back && !s.is_over_velocity && !s.has_overrun_stop_point &&
           !s.will_overrun_stop_point && s.is_valid_yaw
#ifdef LR_CV_BOUNDARY
           && !s.will_cross_uncrossable_bound
#endif
      ;
  }

  rclcpp::Node::SharedPtr node;
#ifndef LR_CV_NODE_PARAMS
  ::control_validator::ParamListener listener;
  ::control_validator::Params params;
#endif
  std::int64_t diag_error_count_threshold;
  autoware::vehicle_info_utils::VehicleInfo vehicle_info;
  cv::LatencyValidator latency;
  cv::LateralJerkValidator lateral_jerk;
  cv::TrajectoryValidator trajectory;
  cv::AccelerationValidator acceleration;
  cv::VelocityValidator velocity;
  cv::OverrunValidator overrun;
  cv::YawValidator yaw;
#ifdef LR_CV_BOUNDARY
  cv::UncrossableBoundDepartureValidator boundary;
#endif
  cv::ControlValidatorStatus status;
  std::shared_ptr<lanelet::LaneletMap> lanelet_map;
};

ControlValidation::ControlValidation(const std::vector<std::string> & param_files, Nanoseconds now)
: impl_(std::make_unique<Impl>(make_component_node("control_validator", param_files, now)))
{
}

ControlValidation::~ControlValidation() = default;

void ControlValidation::set_lanelet_map(std::shared_ptr<lanelet::LaneletMap> map)
{
  impl_->lanelet_map = std::move(map);
}

bool ControlValidation::validate(Nanoseconds now, const ControlValidationInputs & in)
{
  auto & m = *impl_;
  set_component_node_time(*m.node, now);
  // on_control_cmd: the inputs it waits for.
  if (!in.predicted || !in.reference || in.reference->points.size() < 2) {
    return false;
  }
  auto & s = m.status;
  s.stamp = to_stamp(now);

  m.latency.validate(s, in.control_cmd, compat::for_control_validator(*m.node));
  m.lateral_jerk.validate(s, in.kinematics, in.control_cmd, m.vehicle_info.wheel_base_m);
  if (in.predicted->points.size() >= 2) {
    m.trajectory.validate(s, *in.predicted, *in.reference);
#ifdef LR_CV_BOUNDARY
    visualization_msgs::msg::MarkerArray markers;
#ifdef LR_CV_HAZARD
    cv::HazardWarningSources hazard_sources;
    m.boundary.validate(
      s, *in.predicted, in.kinematics, in.acceleration, m.lanelet_map, m.vehicle_info, markers,
      hazard_sources);
#else
    // An underlay without hazard warnings: the boundary validator has no sources to fill.
    m.boundary.validate(
      s, *in.predicted, in.kinematics, in.acceleration, m.lanelet_map, m.vehicle_info, markers);
#endif
#endif
  }
  m.acceleration.validate(s, in.kinematics, in.control_cmd, in.acceleration);
  m.velocity.validate(s, *in.reference, in.kinematics);
  m.overrun.validate(s, *in.reference, in.kinematics);
  m.yaw.validate(s, *in.reference, in.kinematics);

  if (!in.autonomous_control_enabled) {
    Impl::reset_to_valid(s);
  }
  s.invalid_count = Impl::is_all_valid(s) ? 0 : s.invalid_count + 1;
  return true;
}

DiagnosticArray ControlValidation::diagnostics(Nanoseconds now) const
{
  const auto & s = impl_->status;
  const auto threshold = impl_->diag_error_count_threshold;
  DiagnosticArray array;
  array.header.stamp = to_stamp(now);
  // ControlValidator::setup_diag / set_status, in the order the tasks are added.
  const auto add = [&](const std::string & task, bool is_ok, const std::string & message) {
    DiagnosticStatus status;
    status.name = "control_validator: control_validation_" + task;
    status.hardware_id = "control_validator";
    if (is_ok) {
      status.level = DiagnosticStatus::OK;
      status.message = "validated.";
    } else if (s.invalid_count < threshold) {
      status.level = DiagnosticStatus::WARN;
      status.message = message + " (invalid count is less than error threshold: " +
                       std::to_string(s.invalid_count) + " < " + std::to_string(threshold) + ")";
    } else {
      status.level = DiagnosticStatus::ERROR;
      status.message = message;
    }
    array.status.push_back(status);
    return &array.status.back();
  };
  add("max_distance_deviation", s.is_valid_max_distance_deviation, "control output is deviated from trajectory");
  add("acceleration_error", s.is_valid_acc, "Measured acceleration and desired acceleration is deviated");
  add("rolling_back", !s.is_rolling_back, "The vehicle is rolling back. The velocity has the opposite sign to the target.");
  add("over_velocity", !s.is_over_velocity, "The vehicle is over-speeding against the target.");
  add("overrun_stop_point", !s.has_overrun_stop_point, "The vehicle has overrun the front stop point on the trajectory.");
  add(
    "will_overrun_stop_point", !s.will_overrun_stop_point,
    "In a few seconds ago, the vehicle will overrun the front stop point on the trajectory.");
  add("latency", s.is_valid_latency, "The latency is larger than expected value.");
  add("steering_rate", s.is_valid_lateral_jerk, "The lateral jerk is larger than expected value.");
  auto * yaw = add("yaw_deviation", s.is_valid_yaw, "The vehicle yaw has deviated from the trajectory.");
  if (s.is_valid_yaw && s.is_warn_yaw) {
    yaw->level = DiagnosticStatus::WARN;
    yaw->message = "The vehicle yaw is deviating but is still under the error value.";
  }
#ifdef LR_CV_BOUNDARY
  add(
    "uncrossable_bound_departure", !s.will_cross_uncrossable_bound,
    "The control predicted trajectory departs an uncrossable boundary.");
#endif
  return array;
}

bool ControlValidation::is_valid_max_distance_deviation() const
{
  return impl_->status.is_valid_max_distance_deviation;
}
const autoware_control_validator::msg::ControlValidatorStatus & ControlValidation::status() const
{
  return impl_->status;
}
bool ControlValidation::is_rolling_back() const { return impl_->status.is_rolling_back; }
bool ControlValidation::is_valid_yaw() const { return impl_->status.is_valid_yaw; }
bool ControlValidation::is_valid_acc() const { return impl_->status.is_valid_acc; }
bool ControlValidation::will_cross_uncrossable_bound() const
{
#ifdef LR_CV_BOUNDARY
  return impl_->status.will_cross_uncrossable_bound;
#else
  // The status has no such field: a later control_validator left the boundary check to the trajectory validator.
  return false;
#endif
}
}  // namespace lockstep_runner
