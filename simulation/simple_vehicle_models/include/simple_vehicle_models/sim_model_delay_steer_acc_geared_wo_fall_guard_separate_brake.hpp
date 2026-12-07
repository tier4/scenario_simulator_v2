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

#ifndef AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE_HPP_  // NOLINT
#define AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE_HPP_  // NOLINT

#include <Eigen/Core>
#include <Eigen/LU>
#include <deque>
#include <iostream>
#include <queue>
#include <simple_vehicle_models/sim_model_interface.hpp>

namespace autoware::simulator::simple_planning_simulator
{

class SimModelDelaySteerAccGearedWoFallGuardSeparateBrake : public SimModelInterface
{
public:
  /**
   * @param [in] vx_lim velocity limit [m/s]
   * @param [in] steer_lim steering limit [rad]
   * @param [in] vx_rate_lim acceleration limit [m/ss]
   * @param [in] steer_rate_lim steering angular velocity limit [rad/ss]
   * @param [in] wheelbase vehicle wheelbase length [m]
   * @param [in] dt delta time information to set input buffer for delay
   * @param [in] acc_delay time delay for accel command [s]
   * @param [in] acc_time_constant time constant for 1D model of accel dynamics
   * @param [in] steer_delay time delay for steering command [s]
   * @param [in] steer_time_constant time constant for 1D model of steering dynamics
   * @param [in] steer_dead_band dead band for steering angle [rad]
   * @param [in] steer_bias steering bias [rad]
   * @param [in] debug_acc_scaling_factor scaling factor for accel command
   * @param [in] debug_steer_scaling_factor scaling factor for steering command
   * @param [in] k_us understeer gradient [s^2/m]; 0 keeps the ideal bicycle model
   * @param [in] brake_delay time delay for brake command [s]
   * @param [in] brake_time_constant time constant for 1D model of brake dynamics
   * @param [in] debug_brake_scaling_factor scaling factor for brake command
   */
  SimModelDelaySteerAccGearedWoFallGuardSeparateBrake(
    double vx_lim, double steer_lim, double vx_rate_lim, double steer_rate_lim, double wheelbase,
    double dt, double acc_delay, double acc_time_constant, double steer_delay,
    double steer_time_constant, double steer_dead_band, double steer_bias,
    double debug_acc_scaling_factor, double debug_steer_scaling_factor, double k_us,
    double brake_delay, double brake_time_constant, double debug_brake_scaling_factor);

  /**
   * @brief default destructor
   */
  ~SimModelDelaySteerAccGearedWoFallGuardSeparateBrake() = default;

  /**
   * @brief replace the internal delay queues with caller-supplied histories.
   *
   * `acc_queue` holds the getAccQueueSize() most recent pedal commands, oldest first, as a single
   * signed series — the same history the single-pedal models take. The accel and brake pipelines
   * each take the tail they need and keep only their own side of zero, so one supplied history
   * seeds both. With equal dead times this leaves each queue holding what the single queue held,
   * split by sign.
   */
  void setInputQueues(const std::deque<double> & acc_queue, const std::deque<double> & steer_queue);

  /**
   * @brief sizes of the internal delay queues (driven by acc_delay / brake_delay / steer_delay
   *        / dt). The accel size is the longer of the two pedal pipelines, so a caller seeding
   *        the queues supplies enough history for both.
   */
  int getAccQueueSize() const;
  int getSteerQueueSize() const;

private:
  const double MIN_TIME_CONSTANT;  //!< @brief minimum time constant

  enum IDX {
    X = 0,
    Y,
    YAW,
    VX,
    STEER,
    ACCX,
    ACCEL_ACCX,
    BRAKE_ACCX,
  };

  enum IDX_U { PEDAL_ACCX_DES = 0, GEAR, SLOPE_ACCX, STEER_DES };

  //!< @brief indices of the vector `update()` builds for `calcModel()`. It is not the vector
  //!< `setInput()` fills: the pedal command has been split into an accel and a brake channel by
  //!< then, and each has passed through its own dead time. The `UD_` prefix keeps the two sets
  //!< apart, since the enums are unscoped and would otherwise redeclare `GEAR` and the rest.
  enum IDX_UD {
    UD_ACCEL_ACCX_DES = 0,
    UD_BRAKE_ACCX_DES,
    UD_GEAR,
    UD_SLOPE_ACCX,
    UD_STEER_DES,
    UD_DIM,
  };

  const double vx_lim_;          //!< @brief velocity limit [m/s]
  const double vx_rate_lim_;     //!< @brief acceleration limit [m/ss]
  const double steer_lim_;       //!< @brief steering limit [rad]
  const double steer_rate_lim_;  //!< @brief steering angular velocity limit [rad/s]
  const double wheelbase_;       //!< @brief vehicle wheelbase length [m]

  std::deque<double> acc_input_queue_;       //!< @brief buffer for accel command
  std::deque<double> brake_input_queue_;     //!< @brief buffer for brake command
  std::deque<double> steer_input_queue_;     //!< @brief buffer for steering command
  const double acc_delay_;                   //!< @brief time delay for accel command [s]
  const double acc_time_constant_;           //!< @brief time constant for accel dynamics
  const double brake_delay_;                 //!< @brief time delay for brake command [s]
  const double brake_time_constant_;         //!< @brief time constant for brake dynamics
  const double steer_delay_;                 //!< @brief time delay for steering command [s]
  const double steer_time_constant_;         //!< @brief time constant for steering dynamics
  const double steer_dead_band_;             //!< @brief dead band for steering angle [rad]
  const double steer_bias_;                  //!< @brief steering angle bias [rad]
  const double debug_acc_scaling_factor_;    //!< @brief scaling factor for accel command
  const double debug_brake_scaling_factor_;  //!< @brief scaling factor for brake command
  const double debug_steer_scaling_factor_;  //!< @brief scaling factor for steering command
  const double k_us_;                        //!< @brief understeer gradient [s^2/m]

  /**
   * @brief steady-state yaw rate including understeer (k_us) and steer bias.
   *
   *   ω = vx · tan(δ + steer_bias) / (L + k_us · vx²)
   *
   * Reduces to the ideal bicycle model when k_us = 0 and steer_bias = 0.
   */
  double calc_yaw_rate(double vel, double steer) const;

  /**
   * @brief the accel acceleration carried into the body frame, i.e. gated by the gear
   */
  double calc_accel_acc(const Eigen::VectorXd & state, const Eigen::VectorXd & input) const;

  /**
   * @brief the brake acceleration, which is at most zero and is never gated by the gear
   */
  double calc_brake_acc(const Eigen::VectorXd & state) const;

  /**
   * @brief whether the brake can hold the vehicle against the accel and the slope at a standstill
   */
  bool can_hold_at_standstill(const Eigen::VectorXd & state, const Eigen::VectorXd & input) const;

  /**
   * @brief set queue buffer for input command
   * @param [in] dt delta time
   */
  void initializeInputQueue(const double & dt);

  /**
   * @brief get vehicle position x
   */
  double getX() override;

  /**
   * @brief get vehicle position y
   */
  double getY() override;

  /**
   * @brief get vehicle angle yaw
   */
  double getYaw() override;

  /**
   * @brief get vehicle velocity vx
   */
  double getVx() override;

  /**
   * @brief get vehicle lateral velocity
   */
  double getVy() override;

  /**
   * @brief get vehicle longitudinal acceleration
   */
  double getAx() override;

  /**
   * @brief get vehicle angular-velocity wz
   */
  double getWz() override;

  /**
   * @brief get vehicle steering angle
   */
  double getSteer() override;

  /**
   * @brief update vehicle states
   * @param [in] dt delta time [s]
   */
  void update(const double & dt) override;

  /**
   * @brief calculate derivative of states with time delay steering model
   * @param [in] state current model state
   * @param [in] input input vector to model
   */
  Eigen::VectorXd calcModel(const Eigen::VectorXd & state, const Eigen::VectorXd & input) override;
};

}  // namespace autoware::simulator::simple_planning_simulator

// NOLINTNEXTLINE
#endif  // AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE_HPP_
