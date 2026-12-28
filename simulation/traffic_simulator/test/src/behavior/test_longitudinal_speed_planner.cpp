// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <cmath>
#include <geometry_msgs/msg/accel.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <scenario_simulator_exception/exception.hpp>
#include <traffic_simulator/behavior/longitudinal_speed_planning.hpp>

#include "../expect_eq_macros.hpp"

#define EXPECT_CONSTRAINTS_BOUNDED(DATA, lower, upper) \
  EXPECT_GE(DATA.max_speed, lower);                    \
  EXPECT_GE(DATA.max_acceleration, lower);             \
  EXPECT_GE(DATA.max_deceleration, lower);             \
  EXPECT_GE(DATA.max_acceleration_rate, lower);        \
  EXPECT_GE(DATA.max_deceleration_rate, lower);        \
  EXPECT_LE(DATA.max_speed, upper);                    \
  EXPECT_LE(DATA.max_acceleration, upper);             \
  EXPECT_LE(DATA.max_deceleration, upper);             \
  EXPECT_LE(DATA.max_acceleration_rate, upper);        \
  EXPECT_LE(DATA.max_deceleration_rate, upper);

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

class LongitudinalSpeedPlannerTest : public testing::Test
{
protected:
  LongitudinalSpeedPlannerTest()
  : planner(
      traffic_simulator::longitudinal_speed_planning::LongitudinalSpeedPlanner{0.001, "entity"})
  {
  }

  traffic_simulator::longitudinal_speed_planning::LongitudinalSpeedPlanner planner;
};

auto makeTwistWithLinearX(double x) -> geometry_msgs::msg::Twist
{
  return geometry_msgs::build<geometry_msgs::msg::Twist>()
    .linear(geometry_msgs::build<geometry_msgs::msg::Vector3>().x(x).y(0.0).z(0.0))
    .angular(geometry_msgs::build<geometry_msgs::msg::Vector3>().x(0.0).y(0.0).z(0.0));
}

auto makeAccelWithLinearX(double x) -> geometry_msgs::msg::Accel
{
  return geometry_msgs::build<geometry_msgs::msg::Accel>()
    .linear(geometry_msgs::build<geometry_msgs::msg::Vector3>().x(x).y(0.0).z(0.0))
    .angular(geometry_msgs::build<geometry_msgs::msg::Vector3>().x(0.0).y(0.0).z(0.0));
}

/**
 * @note Test basic functionality. Test with an accelerating situation.
 */
TEST_F(LongitudinalSpeedPlannerTest, isAccelerating_true)
{
  EXPECT_TRUE(planner.isAccelerating(2.0, makeTwistWithLinearX(1.0)));
}

/**
 * @note Test basic functionality. Test with non accelerating situation.
 */
TEST_F(LongitudinalSpeedPlannerTest, isAccelerating_false)
{
  EXPECT_FALSE(planner.isAccelerating(2.0, makeTwistWithLinearX(3.0)));
}

/**
 * @note Test basic functionality. Test with a decelerating situation.
 */
TEST_F(LongitudinalSpeedPlannerTest, isDecelerating_true)
{
  EXPECT_TRUE(planner.isDecelerating(2.0, makeTwistWithLinearX(3.0)));
}

/**
 * @note Test basic functionality. Test with non decelerating situation.
 */
TEST_F(LongitudinalSpeedPlannerTest, isDecelerating_false)
{
  EXPECT_FALSE(planner.isDecelerating(2.0, makeTwistWithLinearX(1.0)));
}

/**
 * @note Test calculations correctness of acceleration
 * duration with some positive acceleration and speed substantially below target_speed.
 */
TEST_F(LongitudinalSpeedPlannerTest, getAccelerationDuration_acceleration)
{
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(2.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(0.0)
      .max_deceleration_rate(0.0)
      .max_speed(10.0);

  /**
   * Actual duration calculated by hand based on input.
   * Tolerance value chosen as very small, but acceptable numerical error.
   */
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      8.5, constraints, makeTwistWithLinearX(1.0), makeAccelWithLinearX(1.0)),
    4.0, 1e-5);
}
/**
 * @note Test calculations correctness when difference between getVelocityWithConstantJerk 
 * and target_speed is more than 0.01, https://github.com/tier4/scenario_simulator_v2/issues/1395
 */

TEST_F(LongitudinalSpeedPlannerTest, getAccelerationDuration_targetSpeed_difference)
{
  geometry_msgs::msg::Twist current_twist{};
  geometry_msgs::msg::Accel current_accel{};
  current_twist.linear.x = 1.0;
  current_accel.linear.x = 1.0;

  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(1.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(1.0)
      .max_deceleration_rate(1.0)
      .max_speed(10.0);

  constexpr double epsilon = 1e-5;
  {
    const double target_speed = current_twist.linear.x + epsilon;
    const double result_duration =
      planner.getAccelerationDuration(target_speed, constraints, current_twist, current_accel);
    EXPECT_GE(result_duration, 0.0);
    EXPECT_LE(result_duration, epsilon);
  }
  {
    const double target_speed = current_twist.linear.x + 0.0100;
    const double result_duration =
      planner.getAccelerationDuration(target_speed, constraints, current_twist, current_accel);
    EXPECT_GE(result_duration, 0.0);
    EXPECT_LE(result_duration, 0.0100 + epsilon);
  }
  {
    const double target_speed = current_twist.linear.x + 0.0099;
    const double result_duration =
      planner.getAccelerationDuration(target_speed, constraints, current_twist, current_accel);
    EXPECT_GE(result_duration, 0.0);
    EXPECT_LE(result_duration, 0.0099 + epsilon);
  }
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test function behavior when target_speed is bigger than max speed.
 */
TEST_F(LongitudinalSpeedPlannerTest, getDynamicStates_targetSpeedOverLimit)
{
  const auto current_twist = makeTwistWithLinearX(10.0);
  const auto current_accel = makeAccelWithLinearX(1.0);
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(1.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(1.0)
      .max_deceleration_rate(1.0)
      .max_speed(20.0);

  const auto [result0_twist, result0_accel, result0_jerk] =
    planner.getDynamicStates(100.0, constraints, current_twist, current_accel);

  const auto [result1_twist, result1_accel, result1_jerk] =
    planner.getDynamicStates(constraints.max_speed, constraints, current_twist, current_accel);

  EXPECT_ACCEL_EQ(result0_accel, result1_accel);
  EXPECT_TWIST_EQ(result0_twist, result1_twist);
  EXPECT_DOUBLE_EQ(result0_jerk, result1_jerk);
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test calculations correctness with target_speed = max speed and current speed = 0
 * - goal is to test the situation when acceleration is so long that max jerk is reached.
 */
TEST_F(LongitudinalSpeedPlannerTest, getDynamicStates_maxJerk)
{
  const auto current_twist = makeTwistWithLinearX(0.0);
  const auto current_accel = makeAccelWithLinearX(0.0);
  auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(5.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(5.0)
      .max_deceleration_rate(1.0)
      .max_speed(20.0);

  const double target_speed = constraints.max_speed;

  const double result0_jerk =
    std::get<2>(planner.getDynamicStates(target_speed, constraints, current_twist, current_accel));
  EXPECT_DOUBLE_EQ(result0_jerk, constraints.max_acceleration_rate);

  constraints.max_acceleration_rate = 2.0;
  const double result1_jerk =
    std::get<2>(planner.getDynamicStates(target_speed, constraints, current_twist, current_accel));
  EXPECT_DOUBLE_EQ(result1_jerk, constraints.max_acceleration_rate);
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test calculations correctness with target_speed slightly smaller than current speed
 * - goal is to test the situation when the max jerk is not reached because the target_speed is reached first.
 */
TEST_F(LongitudinalSpeedPlannerTest, getDynamicStates_shortAccel)
{
  auto current_twist = makeTwistWithLinearX(0.0);
  const auto current_accel = makeAccelWithLinearX(0.0);
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(5.0)
      .max_acceleration_rate(5.0)
      .max_deceleration(5.0)
      .max_deceleration_rate(5.0)
      .max_speed(20.0);

  constexpr double speed_difference = 1e-8;
  double target_speed, result_jerk;
  {
    current_twist.linear.x = 10.0;
    target_speed = current_twist.linear.x - speed_difference;
    result_jerk = std::get<2>(
      planner.getDynamicStates(target_speed, constraints, current_twist, current_accel));
    EXPECT_NE(result_jerk, -constraints.max_deceleration_rate);
  }
  {
    current_twist.linear.x = 0.0;
    target_speed = current_twist.linear.x - speed_difference;
    result_jerk = std::get<2>(
      planner.getDynamicStates(target_speed, constraints, current_twist, current_accel));
    EXPECT_NE(result_jerk, -constraints.max_deceleration_rate);
  }
}

/**
 * @note Test functionality used in other classes.
 * Test calculations correctness with target_speed differing from current speed by several units.
 */
TEST_F(LongitudinalSpeedPlannerTest, isTargetSpeedReached_different)
{
  EXPECT_FALSE(planner.isTargetSpeedReached(15.0, makeTwistWithLinearX(13.0), 0.1));
}

/**
 * @note Test functionality used in other classes.
 * Test calculations correctness with target_speed differing from current speed by very small amount
 * - goal is to simulate equal speed but with numerical noise.
 */
TEST_F(LongitudinalSpeedPlannerTest, isTargetSpeedReached_same)
{
  EXPECT_TRUE(planner.isTargetSpeedReached(10.09, makeTwistWithLinearX(10.0), 0.1));
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test calculations correctness with target_speed slightly bigger than current speed
 * - goal is to test the situation when the target speed is reached in little time,
 * so the loop executes only several times.
 */
TEST_F(LongitudinalSpeedPlannerTest, getRunningDistance_shortTime)
{
  const auto current_twist = makeTwistWithLinearX(10.0);
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(18.0)
      .max_acceleration_rate(6.0)
      .max_deceleration(18.0)
      .max_deceleration_rate(6.0)
      .max_speed(70.0);

  constexpr double speed_difference = 0.1;
  const double distance = planner.getRunningDistance(
    current_twist.linear.x + speed_difference, constraints, current_twist,
    makeAccelWithLinearX(0.0), 0.0);

  EXPECT_GE(distance, 0.0);
  const double quad_time = constraints.max_deceleration / constraints.max_deceleration_rate;
  const double lin_time = speed_difference / constraints.max_deceleration;
  EXPECT_LE(distance, current_twist.linear.x * std::max(quad_time, lin_time));
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test calculations correctness with target_speed = 0 and current speed = 50 (or other cruising speed)
 * - goal is to test the situation when the target speed is reached takes longer to reach
 * so the loop has to run multiple times.
 */
TEST_F(LongitudinalSpeedPlannerTest, getRunningDistance_longTime)
{
  const auto current_twist = makeTwistWithLinearX(60.0);
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(1.0)
      .max_acceleration_rate(5.0)
      .max_deceleration(1.0)
      .max_deceleration_rate(5.0)
      .max_speed(70.0);

  constexpr double target_speed = 0.0;
  const double distance = planner.getRunningDistance(
    target_speed, constraints, current_twist, makeAccelWithLinearX(0.0), 0.0);

  EXPECT_GE(distance, 0.0);
  const double quad_time = constraints.max_deceleration / constraints.max_deceleration_rate;
  const double lin_time = (current_twist.linear.x - target_speed) / constraints.max_deceleration;
  EXPECT_LE(distance, current_twist.linear.x * std::max(quad_time, lin_time));
}

/**
 * @note Test functionality aggregation used in other classes.
 * Test calculations correctness with target_speed identical to current speed so that the time is 0.
 */
TEST_F(LongitudinalSpeedPlannerTest, getRunningDistance_zero)
{
  const auto current_twist = makeTwistWithLinearX(10.0);
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(5.0)
      .max_acceleration_rate(5.0)
      .max_deceleration(5.0)
      .max_deceleration_rate(5.0)
      .max_speed(20.0);

  const double distance = planner.getRunningDistance(
    current_twist.linear.x, constraints, current_twist, makeAccelWithLinearX(0.0), 1.0);

  EXPECT_EQ(distance, 0.0);
}

/**
 * @note Test calculations correctness of deceleration duration with zero and non-zero
 * initial deceleration when the target speed requires both quadratic and linear phases.
 */
TEST_F(LongitudinalSpeedPlannerTest, getAccelerationDuration_deceleration)
{
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(0.0)
      .max_acceleration_rate(0.0)
      .max_deceleration(3.0)
      .max_deceleration_rate(1.0)
      .max_speed(20.0);

  // 3.0 s quadratic ramp (0 -> -3.0 m/s^2, drops 4.5 m/s) + 5.5 / 3.0 s linear phase.
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      0.0, constraints, makeTwistWithLinearX(10.0), makeAccelWithLinearX(0.0)),
    3.0 + 5.5 / 3.0, 1e-5);

  // 2.0 s quadratic ramp (-1.0 -> -3.0 m/s^2, drops 4.0 m/s) + 6.0 / 3.0 s linear phase.
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      0.0, constraints, makeTwistWithLinearX(10.0), makeAccelWithLinearX(-1.0)),
    4.0, 1e-5);
}

/**
 * @note Test calculations correctness when target speed is reached during the quadratic
 * jerk phase for both deceleration and acceleration (must use target_speed, not max_speed).
 */
TEST_F(LongitudinalSpeedPlannerTest, getAccelerationDuration_quadraticOnly)
{
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(5.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(3.0)
      .max_deceleration_rate(1.0)
      .max_speed(20.0);

  // Deceleration 10 -> 9 with a0=0, j=-1: t = sqrt(2).
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      9.0, constraints, makeTwistWithLinearX(10.0), makeAccelWithLinearX(0.0)),
    std::sqrt(2.0), 1e-5);

  // Deceleration 10 -> 8 with a0=-1, j=-1: -0.5*t^2 - t + 2 = 0 => t = -1 + sqrt(5).
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      8.0, constraints, makeTwistWithLinearX(10.0), makeAccelWithLinearX(-1.0)),
    -1.0 + std::sqrt(5.0), 1e-5);

  // Acceleration 0 -> 2 with a0=0, j=+1: t = sqrt(4) = 2.0.
  EXPECT_NEAR(
    planner.getAccelerationDuration(
      2.0, constraints, makeTwistWithLinearX(0.0), makeAccelWithLinearX(0.0)),
    2.0, 1e-5);
}

/**
 * @note Test deceleration duration when target speed is within or just beyond the 0.01
 * tolerance of current speed.
 */
TEST_F(LongitudinalSpeedPlannerTest, getAccelerationDuration_decelerationTargetSpeed_difference)
{
  const auto current_twist = makeTwistWithLinearX(1.0);
  const auto current_accel = makeAccelWithLinearX(-1.0);

  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(1.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(1.0)
      .max_deceleration_rate(1.0)
      .max_speed(10.0);

  constexpr double epsilon = 1e-5;
  for (const double delta : {epsilon, 0.0100, 0.0099}) {
    const double result_duration = planner.getAccelerationDuration(
      current_twist.linear.x - delta, constraints, current_twist, current_accel);
    EXPECT_GE(result_duration, 0.0);
    EXPECT_LE(result_duration, delta + epsilon);
  }
}

/**
 * @note Test planConstraintsFromJerkAndTimeConstraint for deceleration in both the
 * quadratic-only branch and the trapezoidal branch, including forward rollouts through
 * getDynamicStates to verify deceleration stays non-positive and reaches the target speed.
 */
TEST_F(LongitudinalSpeedPlannerTest, planConstraintsFromJerkAndTimeConstraint_deceleration)
{
  auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(3.0)
      .max_acceleration_rate(2.0)
      .max_deceleration(3.0)
      .max_deceleration_rate(1.0)
      .max_speed(20.0);

  // Trapezoidal branch (quad_duration=3.0 < T=5.0), a0=0.0: 10 -> 0 in 5.0 s.
  {
    auto twist = makeTwistWithLinearX(10.0);
    auto accel = makeAccelWithLinearX(0.0);
    const auto planned =
      planner.planConstraintsFromJerkAndTimeConstraint(0.0, twist, accel, 5.0, constraints);
    EXPECT_NEAR(planned.max_deceleration, 5.0 - std::sqrt(5.0), 1e-6);
    EXPECT_DOUBLE_EQ(planned.max_deceleration_rate, 1.0);
    EXPECT_DOUBLE_EQ(planned.max_acceleration_rate, 2.0);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);

    for (int step = 0; step < 5000; ++step) {
      std::tie(twist, accel, std::ignore) =
        planner.getDynamicStates(0.0, planned, twist, accel);
      EXPECT_LE(accel.linear.x, 1e-9);
    }
    EXPECT_NEAR(twist.linear.x, 0.0, 0.02);
  }

  // Trapezoidal branch with non-zero initial deceleration a0=-1.0: 10 -> 0 in 5.0 s.
  {
    const auto planned = planner.planConstraintsFromJerkAndTimeConstraint(
      0.0, makeTwistWithLinearX(10.0), makeAccelWithLinearX(-1.0), 5.0, constraints);
    EXPECT_NEAR(planned.max_deceleration, 6.0 - std::sqrt(15.0), 1e-6);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);
  }

  // Trapezoidal branch with jd=2.0: 20 -> 10 in 6.0 s.
  {
    auto high_jerk_constraints = constraints;
    high_jerk_constraints.max_deceleration_rate = 2.0;
    const auto planned = planner.planConstraintsFromJerkAndTimeConstraint(
      10.0, makeTwistWithLinearX(20.0), makeAccelWithLinearX(0.0), 6.0, high_jerk_constraints);
    EXPECT_NEAR(planned.max_deceleration, 12.0 - std::sqrt(104.0), 1e-6);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);
  }

  // Quadratic-only branch (quad_duration=sqrt(10) >= T=2.0): 10 -> 5 in 2.0 s.
  {
    auto high_decel_constraints = constraints;
    high_decel_constraints.max_deceleration = 10.0;
    auto twist = makeTwistWithLinearX(10.0);
    auto accel = makeAccelWithLinearX(0.0);
    const auto planned = planner.planConstraintsFromJerkAndTimeConstraint(
      5.0, twist, accel, 2.0, high_decel_constraints);
    EXPECT_NEAR(planned.max_deceleration_rate, 2.5, 1e-6);
    EXPECT_DOUBLE_EQ(planned.max_acceleration_rate, high_decel_constraints.max_acceleration_rate);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);

    for (int step = 0; step < 2000; ++step) {
      std::tie(twist, accel, std::ignore) =
        planner.getDynamicStates(5.0, planned, twist, accel);
      EXPECT_LE(accel.linear.x, 1e-9);
    }
    EXPECT_NEAR(twist.linear.x, 5.0, 0.02);
  }

  // Negative discriminant: 10 -> 0 in 4.0 s is unreachable with max_deceleration_rate=1.0.
  EXPECT_THROW(
    planner.planConstraintsFromJerkAndTimeConstraint(
      0.0, makeTwistWithLinearX(10.0), makeAccelWithLinearX(0.0), 4.0, constraints),
    common::SemanticError);
}

/**
 * @note Test planConstraintsFromJerkAndTimeConstraint for acceleration does not overwrite
 * deceleration rate constraints in the quadratic-only branch.
 */
TEST_F(LongitudinalSpeedPlannerTest, planConstraintsFromJerkAndTimeConstraint_acceleration)
{
  const auto constraints =
    traffic_simulator_msgs::build<traffic_simulator_msgs::msg::DynamicConstraints>()
      .max_acceleration(5.0)
      .max_acceleration_rate(1.0)
      .max_deceleration(3.0)
      .max_deceleration_rate(3.0)
      .max_speed(20.0);

  // Quadratic-only branch (quad_duration=2.0 >= T=2.0): 0 -> 2 in 2.0 s.
  {
    const auto planned = planner.planConstraintsFromJerkAndTimeConstraint(
      2.0, makeTwistWithLinearX(0.0), makeAccelWithLinearX(0.0), 2.0, constraints);
    EXPECT_NEAR(planned.max_acceleration_rate, 1.0, 1e-6);
    EXPECT_DOUBLE_EQ(planned.max_deceleration_rate, 3.0);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);
  }

  // Trapezoidal branch (quad_duration=3.0 < T=5.0): 0 -> 10 in 5.0 s with max_acceleration=3.0.
  {
    auto trap_constraints = constraints;
    trap_constraints.max_acceleration = 3.0;
    const auto planned = planner.planConstraintsFromJerkAndTimeConstraint(
      10.0, makeTwistWithLinearX(0.0), makeAccelWithLinearX(0.0), 5.0, trap_constraints);
    EXPECT_NEAR(planned.max_acceleration, 5.0 - std::sqrt(5.0), 1e-6);
    EXPECT_DOUBLE_EQ(planned.max_deceleration_rate, 3.0);
    EXPECT_CONSTRAINTS_BOUNDED(planned, 0.0, 20.0);
  }
}
