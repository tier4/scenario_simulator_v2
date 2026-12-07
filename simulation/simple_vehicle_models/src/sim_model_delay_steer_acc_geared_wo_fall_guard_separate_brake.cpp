// Copyright 2026 The Autoware Foundation.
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

#include <algorithm>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <simple_vehicle_models/sim_model_delay_steer_acc_geared_wo_fall_guard_separate_brake.hpp>

namespace autoware::simulator::simple_planning_simulator
{

SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::
  SimModelDelaySteerAccGearedWoFallGuardSeparateBrake(
    double vx_lim, double steer_lim, double vx_rate_lim, double steer_rate_lim, double wheelbase,
    double dt, double acc_delay, double acc_time_constant, double steer_delay,
    double steer_time_constant, double steer_dead_band, double steer_bias,
    double debug_acc_scaling_factor, double debug_steer_scaling_factor, double k_us,
    double brake_delay, double brake_time_constant, double debug_brake_scaling_factor)
: SimModelInterface(8 /* dim x */, 4 /* dim u */),
  MIN_TIME_CONSTANT(0.03),
  vx_lim_(vx_lim),
  vx_rate_lim_(vx_rate_lim),
  steer_lim_(steer_lim),
  steer_rate_lim_(steer_rate_lim),
  wheelbase_(wheelbase),
  acc_delay_(acc_delay),
  acc_time_constant_(std::max(acc_time_constant, MIN_TIME_CONSTANT)),
  brake_delay_(brake_delay),
  brake_time_constant_(std::max(brake_time_constant, MIN_TIME_CONSTANT)),
  steer_delay_(steer_delay),
  steer_time_constant_(std::max(steer_time_constant, MIN_TIME_CONSTANT)),
  steer_dead_band_(steer_dead_band),
  steer_bias_(steer_bias),
  debug_acc_scaling_factor_(std::max(debug_acc_scaling_factor, 0.0)),
  debug_brake_scaling_factor_(std::max(debug_brake_scaling_factor, 0.0)),
  debug_steer_scaling_factor_(std::max(debug_steer_scaling_factor, 0.0)),
  k_us_(k_us)
{
  initializeInputQueue(dt);
}

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::calc_yaw_rate(
  double vel, double steer) const
{
  const double denom = wheelbase_ + k_us_ * vel * vel;
  return vel * std::tan(steer + steer_bias_) / denom;
}

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::calc_accel_acc(
  const Eigen::VectorXd & state, const Eigen::VectorXd & input) const
{
  using autoware_vehicle_msgs::msg::GearCommand;
  // clipped so that a gain above one cannot carry the target past the limit; the pair is clipped
  // again in `calcModel()` once the two are combined
  const double accel_acc = std::clamp(state(IDX::ACCEL_ACCX), -vx_rate_lim_, vx_rate_lim_);
  const auto gear = input(IDX_UD::UD_GEAR);
  if (gear == GearCommand::NEUTRAL || gear == GearCommand::NONE || gear == GearCommand::PARK) {
    return 0.0;
  } else if (gear == GearCommand::REVERSE || gear == GearCommand::REVERSE_2) {
    return -accel_acc;
  } else {
    return accel_acc;
  }
}

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::calc_brake_acc(
  const Eigen::VectorXd & state) const
{
  return std::clamp(state(IDX::BRAKE_ACCX), -vx_rate_lim_, vx_rate_lim_);
}

bool SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::can_hold_at_standstill(
  const Eigen::VectorXd & state, const Eigen::VectorXd & input) const
{
  const double unbalanced = calc_accel_acc(state, input) + input(IDX_UD::UD_SLOPE_ACCX);
  return std::abs(unbalanced) <= -calc_brake_acc(state);
}

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getX() { return state_(IDX::X); }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getY() { return state_(IDX::Y); }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getYaw() { return state_(IDX::YAW); }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getVx() { return state_(IDX::VX); }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getVy() { return 0.0; }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getAx() { return state_(IDX::ACCX); }

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getWz()
{
  return calc_yaw_rate(state_(IDX::VX), state_(IDX::STEER));
}

double SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getSteer()
{
  // Steer bias now enters the yaw equation (calc_yaw_rate, as the viewer's β), not the
  // measured-steer/tracking loop, so that the bias produces a net yaw offset instead of being
  // cancelled by the steer controller. The reported/tracked steer is the actual state value.
  // This follows the sibling wo_fall_guard in this package, not the simple_sensor_simulator copy
  // this model was ported from; identification reads steer_bias as a yaw offset.
  return state_(IDX::STEER);
}

void SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::update(const double & dt)
{
  Eigen::VectorXd delayed_input = Eigen::VectorXd::Zero(IDX_UD::UD_DIM);

  // split the pedal command into an accel and a brake channel, which is additive because
  // max(u, 0) + min(u, 0) == u, and give each its own dead time
  acc_input_queue_.push_back(std::max(input_(IDX_U::PEDAL_ACCX_DES), 0.0));
  brake_input_queue_.push_back(std::min(input_(IDX_U::PEDAL_ACCX_DES), 0.0));
  delayed_input(IDX_UD::UD_ACCEL_ACCX_DES) = acc_input_queue_.front();
  delayed_input(IDX_UD::UD_BRAKE_ACCX_DES) = brake_input_queue_.front();
  acc_input_queue_.pop_front();
  brake_input_queue_.pop_front();
  steer_input_queue_.push_back(input_(IDX_U::STEER_DES));
  delayed_input(IDX_UD::UD_STEER_DES) = steer_input_queue_.front();
  steer_input_queue_.pop_front();
  delayed_input(IDX_UD::UD_GEAR) = input_(IDX_U::GEAR);
  delayed_input(IDX_UD::UD_SLOPE_ACCX) = input_(IDX_U::SLOPE_ACCX);

  const auto prev_state = state_;
  updateEuler(dt, delayed_input);
  // we cannot use updateRungeKutta() because the differentiability or the continuity condition is
  // not satisfied, but we can use Runge-Kutta method with code reconstruction.

  // take velocity limit explicitly
  state_(IDX::VX) = std::clamp(state_(IDX::VX), -vx_lim_, vx_lim_);

  // take the actuator sign limits explicitly: a forward Euler step with dt > tau overshoots
  state_(IDX::ACCEL_ACCX) = std::max(state_(IDX::ACCEL_ACCX), 0.0);
  state_(IDX::BRAKE_ACCX) = std::min(state_(IDX::BRAKE_ACCX), 0.0);

  if (
    prev_state(IDX::VX) * state_(IDX::VX) <= 0.0 && can_hold_at_standstill(state_, delayed_input)) {
    // stop condition is satisfied
    state_(IDX::VX) = 0.0;
  }

  state_(IDX::ACCX) = (state_(IDX::VX) - prev_state(IDX::VX)) / dt;
}

void SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::initializeInputQueue(const double & dt)
{
  size_t acc_input_queue_size = static_cast<size_t>(round(acc_delay_ / dt));
  acc_input_queue_.resize(acc_input_queue_size);
  std::fill(acc_input_queue_.begin(), acc_input_queue_.end(), 0.0);

  size_t brake_input_queue_size = static_cast<size_t>(round(brake_delay_ / dt));
  brake_input_queue_.resize(brake_input_queue_size);
  std::fill(brake_input_queue_.begin(), brake_input_queue_.end(), 0.0);

  size_t steer_input_queue_size = static_cast<size_t>(round(steer_delay_ / dt));
  steer_input_queue_.resize(steer_input_queue_size);
  std::fill(steer_input_queue_.begin(), steer_input_queue_.end(), 0.0);
}

void SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::setInputQueues(
  const std::deque<double> & acc_queue, const std::deque<double> & steer_queue)
{
  // Each pipeline takes the tail it needs and keeps only its own side of zero, because
  // max(u, 0) + min(u, 0) == u: one signed history seeds both without losing anything.
  const auto seed = [&acc_queue](std::deque<double> & queue, bool accel) {
    std::fill(queue.begin(), queue.end(), 0.0);
    const size_t n = std::min(queue.size(), acc_queue.size());
    for (size_t i = 0; i < n; ++i) {
      const double u = acc_queue[acc_queue.size() - n + i];
      queue[queue.size() - n + i] = accel ? std::max(u, 0.0) : std::min(u, 0.0);
    }
  };
  seed(acc_input_queue_, true);
  seed(brake_input_queue_, false);
  steer_input_queue_ = steer_queue;
}

int SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getAccQueueSize() const
{
  // The longer pipeline, so that a caller seeding the queues supplies enough history for both.
  return static_cast<int>(std::max(acc_input_queue_.size(), brake_input_queue_.size()));
}

int SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::getSteerQueueSize() const
{
  return static_cast<int>(steer_input_queue_.size());
}

Eigen::VectorXd SimModelDelaySteerAccGearedWoFallGuardSeparateBrake::calcModel(
  const Eigen::VectorXd & state, const Eigen::VectorXd & input)
{
  const double vel = std::clamp(state(IDX::VX), -vx_lim_, vx_lim_);
  const double accel_acc = std::clamp(state(IDX::ACCEL_ACCX), -vx_rate_lim_, vx_rate_lim_);
  const double brake_acc = std::clamp(state(IDX::BRAKE_ACCX), -vx_rate_lim_, vx_rate_lim_);
  const double yaw = state(IDX::YAW);
  const double steer = state(IDX::STEER);
  const double accel_acc_des =
    std::clamp(input(IDX_UD::UD_ACCEL_ACCX_DES), -vx_rate_lim_, vx_rate_lim_) *
    debug_acc_scaling_factor_;
  const double brake_acc_des =
    std::clamp(input(IDX_UD::UD_BRAKE_ACCX_DES), -vx_rate_lim_, vx_rate_lim_) *
    debug_brake_scaling_factor_;
  const double steer_des =
    std::clamp(input(IDX_UD::UD_STEER_DES), -steer_lim_, steer_lim_) * debug_steer_scaling_factor_;
  // NOTE: `steer_des` is calculated by control from measured values. getSteer() also gets the
  // measured value. The steer_rate used in the motion calculation is obtained from these
  // differences.
  const double steer_diff = getSteer() - steer_des;
  const double steer_diff_with_dead_band = std::invoke([&]() {
    if (steer_diff > steer_dead_band_) {
      return steer_diff - steer_dead_band_;
    } else if (steer_diff < -steer_dead_band_) {
      return steer_diff + steer_dead_band_;
    } else {
      return 0.0;
    }
  });
  const double steer_rate = std::clamp(
    -steer_diff_with_dead_band / steer_time_constant_, -steer_rate_lim_, steer_rate_lim_);

  Eigen::VectorXd d_state = Eigen::VectorXd::Zero(dim_x_);

  d_state(IDX::X) = vel * cos(yaw);
  d_state(IDX::Y) = vel * sin(yaw);
  d_state(IDX::YAW) = calc_yaw_rate(vel, steer);
  // each channel is carried into the body frame on its own before the two are added: the accel
  // is gated by the gear, the brake is not, since it always opposes the direction of travel
  d_state(IDX::VX) = [&] {
    using autoware_vehicle_msgs::msg::GearCommand;
    const auto gear = input(IDX_UD::UD_GEAR);
    const double slope_acc = input(IDX_UD::UD_SLOPE_ACCX);
    if (gear == GearCommand::NONE || gear == GearCommand::PARK) {
      return 0.0;
    }
    const double accel_acc_body = calc_accel_acc(state, input);
    // `brake_acc` is at most zero, so adding it while moving forward and subtracting it while
    // moving backward always slows the vehicle down. The two are clipped together: the gear and
    // the direction of travel disagree while the vehicle rolls back, and the channels then push
    // the same way, so clipping them apart would let the pair reach twice the limit.
    if (vel > 0.0) {
      return std::clamp(accel_acc_body + brake_acc, -vx_rate_lim_, vx_rate_lim_) + slope_acc;
    } else if (vel < 0.0) {
      return std::clamp(accel_acc_body - brake_acc, -vx_rate_lim_, vx_rate_lim_) + slope_acc;
    } else if (can_hold_at_standstill(state, input)) {
      return 0.0;
    } else {
      const double unbalanced = accel_acc_body + slope_acc;
      return unbalanced - std::copysign(brake_acc, unbalanced);
    }
  }();
  d_state(IDX::STEER) = steer_rate;
  d_state(IDX::ACCEL_ACCX) = -(accel_acc - accel_acc_des) / acc_time_constant_;
  d_state(IDX::BRAKE_ACCX) = -(brake_acc - brake_acc_des) / brake_time_constant_;

  return d_state;
}

}  // namespace autoware::simulator::simple_planning_simulator
