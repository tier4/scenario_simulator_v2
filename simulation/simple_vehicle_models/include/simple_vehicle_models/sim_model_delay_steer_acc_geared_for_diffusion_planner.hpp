// Copyright 2025 The Autoware Foundation.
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

#ifndef AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER_HPP_  // NOLINT
#define AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER_HPP_  // NOLINT

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <deque>
#include <iostream>
#include <queue>
#include <simple_vehicle_models/sim_model_interface.hpp>

namespace autoware::simulator::simple_planning_simulator
{

/**
 * @brief 継続改良のための汎用派生モデル（初出は diffusion planner のモデル差し替え用途）。
 *
 * SimModelDelaySteerAccGearedWoFallGuard の忠実なコピーを土台に、ステア・加速度チャネルの
 * むだ時間を「指令のみ遅延（入力キュー）」から「右辺全体の遅延（full-RHS delay）」へ拡張した
 * 派生。以後の物理項の追加はこの 1 モデルに蓄積する想定で、特定機能名に依存しない汎用名とする。
 *
 * ## wo_fall_guard との差分（full-RHS delay）
 * wo_fall_guard はステア/加速度の「指令」だけを入力キューで t−d 遅延させ、状態フィードバック
 * （現ステア角・現 pedal 加速度）は現在値のまま用いる。本モデルはこれに加えて、ステア式・加速度
 * 式が参照する「状態」も t−d でサンプリングする。すなわち各チャネル c の右辺全体を t−d_c で
 * 評価する（Python 側 vehicle_model_fitting の統一枠組みと 1:1 対応）。
 *   - ステア式(STEER): steer_rate = f(STEER(t−d_steer), steer_des(t−d_steer))
 *   - 加速度式(PEDAL_ACCX): -(pedal(t−d_acc) − a_target)/τ, a_target = pedal_des(t−d_acc)
 * 位置式(X,Y)・ヨー式(YAW)・速度式(VX, ギア則) は遅延を持たない（現在状態で評価）。ヨー観測
 * 遅延 d_tt はこのフェーズの対象外（将来この派生へ追加）。
 *
 * ## 遅延状態の凍結（Python の per-step 凍結 RHS との一致）
 * 遅延状態は update() 冒頭で一度だけ取り出してメンバに凍結し、Euler 積分で定数として用いる。
 * 指令遅延も update() ごとに 1 回だけ進むため、ステア/加速度チャネルの微分は dt 区間で定数となり、
 * Python が 1 ステップで e_eff/e_a_eff を 1 回だけ計算して RK4 の全段で凍結するのと等価になる。
 *
 * ## 退化性（bit 一致ゲート）
 * 全遅延 = 0 のとき、遅延状態 = 現在状態が一致するため、本モデルは wo_fall_guard と bit 単位で
 * 一致する（配管全体の検証アンカー）。
 */
class SimModelDelaySteerAccGearedForDiffusionPlanner : public SimModelInterface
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
   * @param [in] k_us understeer coefficient [rad/(m/s²)]; 0 = ideal bicycle model
   *
   * @note 全遅延 = 0 のとき wo_fall_guard と bit 一致。
   */
  SimModelDelaySteerAccGearedForDiffusionPlanner(
    double vx_lim, double steer_lim, double vx_rate_lim, double steer_rate_lim, double wheelbase,
    double dt, double acc_delay, double acc_time_constant, double steer_delay,
    double steer_time_constant, double steer_dead_band, double steer_bias,
    double debug_acc_scaling_factor, double debug_steer_scaling_factor, double k_us,
    double xy_heading_rate_coeff, bool use_rk4);

  /**
   * @brief default destructor
   */
  ~SimModelDelaySteerAccGearedForDiffusionPlanner() = default;

  /**
   * @brief replace internal acc / steer delay queues with caller-supplied histories.
   *        Used by C wrapper to inject actual past command history for per-step
   *        real-vs-sim replay (see vehicle_model_c_wrapper.cpp).
   */
  void setInputQueues(const std::deque<double> & acc_queue, const std::deque<double> & steer_queue);

  /**
   * @brief re-fill the delayed-state history buffers (STEER / PEDAL_ACCX / VX) with a constant
   *        equal to the current state. Call after seeding the state (reset / warmup restore) so the
   *        full-RHS delay reads the steady pre-window state, not the warm-up transient.
   */
  void resetStateQueues();

  /**
   * @brief fill the steer command queue and the delayed steer history with `steer`, so that a
   *        steer seeded from outside is neither pulled toward a stale command nor read back late.
   */
  void holdSteer(double steer);

  /**
   * @brief sizes of the internal delay queues (driven by acc_delay / steer_delay / dt).
   */
  int getAccQueueSize() const;
  int getSteerQueueSize() const;

  /**
   * @brief time the vehicle stays held after the delayed accel command turns positive while it is
   *        stopped (brake release before it starts to move). 0 keeps the command as is.
   */
  void setStartDeadTime(const double start_dead_time) { start_dead_time_ = std::max(start_dead_time, 0.0); }
  void setFirstStartDeadTime(const double first_start_dead_time)
  {
    first_start_dead_time_ = std::max(first_start_dead_time, 0.0);
  }

  /**
   * @brief whether the steer / accel channels also take their state feedback at t-d (full-RHS
   *        delay, the default). false delays only the commands, as wo_fall_guard does: with no
   *        other term set and Euler integration the model is then wo_fall_guard. A description
   *        whose values were made for wo_fall_guard (input-only delay) can go unstable with the
   *        full-RHS delay once delay / time_constant exceeds about pi/2.
   */
  void setStateFeedbackDelay(const bool delayed) { state_feedback_delay_ = delayed; }

  /**
   * @brief structure terms beyond the base model; the defaults (all 0, decel = accel) keep it.
   * @param [in] yaw_steer_time_constant lag from the steer state to the tire angle that drives yaw [s]
   * @param [in] yaw_steer_time_constant_per_speed growth of that lag with |vx| [s/(m/s)]
   * @param [in] course_lead_time the travel direction leads yaw by this times the yaw rate the
   *             un-lagged steer state would give minus the actual one [s]
   * @param [in] steer_us_comp understeer compensation the vehicle interface applies to the steer
   *             command, (1 + steer_us_comp · vx² / L); the steer state is then the actuator angle
   *             and the reported steer is that angle divided back by the ratio, as the interface
   *             republishes it
   * @param [in] decel_scaling_factor scaling of a negative accel command (< 0: as accel)
   * @param [in] decel_time_constant accel time constant for a negative command (< 0: as accel)
   */
  void setStructure(
    double yaw_steer_time_constant, double yaw_steer_time_constant_per_speed,
    double course_lead_time, double steer_us_comp, double decel_scaling_factor,
    double decel_time_constant);

  /**
   * @brief make the tire angle that drives yaw follow the current steer state (after the state is
   *        set from outside).
   */
  void syncYawSteer();

private:
  const double MIN_TIME_CONSTANT;  //!< @brief minimum time constant

  enum IDX {
    X = 0,
    Y,
    YAW,
    VX,
    STEER,
    ACCX,
    PEDAL_ACCX,
  };
  enum IDX_U { PEDAL_ACCX_DES = 0, GEAR, SLOPE_ACCX, STEER_DES };

  const double vx_lim_;          //!< @brief velocity limit [m/s]
  const double vx_rate_lim_;     //!< @brief acceleration limit [m/ss]
  const double steer_lim_;       //!< @brief steering limit [rad]
  const double steer_rate_lim_;  //!< @brief steering angular velocity limit [rad/s]
  const double wheelbase_;       //!< @brief vehicle wheelbase length [m]

  std::deque<double> acc_input_queue_;    //!< @brief buffer for accel command
  std::deque<double> steer_input_queue_;  //!< @brief buffer for steering command
  // full-RHS delay: 状態フィードバックも t−d でサンプリングするための状態履歴バッファ。
  // dt 粒度（指令キューと同サイズ round(delay/dt)）で保持する。
  std::deque<double> steer_state_queue_;  //!< @brief buffer for STEER state (delayed feedback)
  std::deque<double> pedal_state_queue_;  //!< @brief buffer for PEDAL_ACCX state (delayed feedback)
  // update() 冒頭で 1 回だけ取り出し、calcModel が参照する凍結遅延状態。
  double delayed_steer_state_ = 0.0;  //!< @brief STEER at t−steer_delay (frozen per update)
  double delayed_pedal_state_ = 0.0;  //!< @brief PEDAL_ACCX at t−acc_delay (frozen per update)
  const double acc_delay_;            //!< @brief time delay for accel command [s]
  const double acc_time_constant_;    //!< @brief time constant for accel dynamics
  const double steer_delay_;          //!< @brief time delay for steering command [s]
  const double steer_time_constant_;  //!< @brief time constant for steering dynamics
  const double steer_dead_band_;      //!< @brief dead band for steering angle [rad]
  const double steer_bias_;           //!< @brief steering angle bias [rad]
  const double debug_acc_scaling_factor_;    //!< @brief scaling factor for accel command
  const double debug_steer_scaling_factor_;  //!< @brief scaling factor for steering command
  const double k_us_;                        //!< @brief understeer coefficient [rad/(m/s²)]
  const double xy_heading_rate_coeff_;       //!< @brief xy heading rate coefficient
  const bool use_rk4_;                       //!< @brief whether to use Runge-Kutta integration
  double start_dead_time_ = 0.0;             //!< @brief hold after a start command at standstill [s]
  double first_start_dead_time_ = 0.0;       //!< @brief hold of the first start, when longer [s]
  bool state_feedback_delay_ = true;         //!< @brief full-RHS delay (see setStateFeedbackDelay)
  int starts_held_ = 0;                      //!< @brief starts whose hold has run out
  double start_hold_elapsed_ = 0.0;          //!< @brief time held since the start command [s]
  double stopped_acc_des_ = 0.0;             //!< @brief last non-positive accel command at standstill
  double yaw_steer_time_constant_ = 0.0;     //!< @brief steer-to-yaw lag at standstill [s]
  double yaw_steer_time_constant_per_speed_ = 0.0;  //!< @brief its growth with |vx| [s/(m/s)]
  double course_lead_time_ = 0.0;            //!< @brief travel direction lead over yaw [s]
  double steer_us_comp_ = 0.0;               //!< @brief understeer compensation on the command
  double decel_scaling_factor_ = -1.0;       //!< @brief negative-command scaling (< 0: as accel)
  double decel_time_constant_ = -1.0;        //!< @brief negative-command time constant (< 0: as accel)
  double yaw_steer_ = 0.0;                   //!< @brief tire angle that drives yaw (lagged steer)

  bool hasYawSteerLag() const
  {
    return yaw_steer_time_constant_ > 0.0 || yaw_steer_time_constant_per_speed_ > 0.0;
  }
  double usRatio(double vel) const
  {
    return vel > 0.0 ? 1.0 + steer_us_comp_ * vel * vel / wheelbase_ : 1.0;
  }

  /**
   * @brief steady-state yaw rate including understeer (k_us) and steer bias.
   *
   *   ω = vx · tan(δ + steer_bias) / (L + k_us · vx²)
   *
   * Reduces to the ideal bicycle model when k_us = 0 and steer_bias = 0.
   */
  double calc_yaw_rate(double vel, double steer) const;

  /**
   * @brief set queue buffer for input command
   * @param [in] dt delta time
   */
  void initializeInputQueue(const double & dt);

  /**
   * @brief set queue buffer for delayed state feedback (STEER / PEDAL_ACCX / VX)
   * @param [in] dt delta time
   */
  void initializeStateQueue(const double & dt);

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
#endif  // AUTOWARE__SIMPLE_VEHICLE_MODELS__SIM_MODEL_DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER_HPP_
