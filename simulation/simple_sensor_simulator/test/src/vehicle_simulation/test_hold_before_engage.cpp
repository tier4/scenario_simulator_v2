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

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <simple_sensor_simulator/vehicle_simulation/ego_entity_simulation.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>
#include <traffic_simulator/utils/lanelet_map.hpp>

#include <gtest/gtest.h>

class HoldBeforeEngage : public testing::TestWithParam<std::string>
{
protected:
  static void SetUpTestSuite()
  {
    const auto path = ament_index_cpp::get_package_share_directory("default_vehicle_description") +
                      "/config/simulator_model.param.yaml";
    const char * argv[] = {"test_hold_before_engage", "--ros-args", "--params-file", path.c_str()};
    rclcpp::init(4, argv);
    traffic_simulator::lanelet_map::activate(
      ament_index_cpp::get_package_share_directory("traffic_simulator") +
      "/map/slope/lanelet2_map.osm");
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  auto makeEgo(const std::string & model)
  {
    common::getParameterNode().set_parameter(rclcpp::Parameter("vehicle_model_type", model));
    traffic_simulator_msgs::msg::LaneletPose lane;
    lane.lanelet_id = 7;
    lane.s = 12.5;
    traffic_simulator_msgs::msg::EntityStatus status;
    status.name = "ego";
    status.pose = traffic_simulator::lanelet_wrapper::pose::toMapPose(lane, true).pose;
    traffic_simulator_msgs::msg::VehicleParameters parameters;
    parameters.axles.front_axle.position_x = 1.5;
    parameters.axles.rear_axle.position_x = -1.5;
    parameters.axles.front_axle.max_steering = 0.7;
    parameters.performance.max_speed = 30.0;
    parameters.performance.max_acceleration = 10.0;
    return std::make_unique<vehicle_simulation::EgoEntitySimulation>(
      status, parameters, 1.0 / 30.0, rclcpp::Parameter("use_sim_time", false), true);
  }
};

TEST_P(HoldBeforeEngage, HoldsPoseWhileTimeAdvancesAndThenAllowsMotion)
{
  auto ego = makeEgo(GetParam());
  auto control = std::make_shared<concealer::AutowareUniverse::Control>();
  control->longitudinal.velocity = 2.0;
  control->longitudinal.acceleration = 2.0;
  std::atomic_store(
    &ego->autoware->getCommand.current_value,
    std::shared_ptr<const concealer::AutowareUniverse::Control>(control));
  auto gear = std::make_shared<concealer::AutowareUniverse::GearCommand>();
  gear->command = concealer::AutowareUniverse::GearCommand::DRIVE;
  std::atomic_store(
    &ego->autoware->getGearCommand.current_value,
    std::shared_ptr<const concealer::AutowareUniverse::GearCommand>(gear));

  const auto before = ego->getStatus();
  auto candidates = std::make_shared<concealer::AutowareUniverse::CandidateTrajectories>();
  candidates->candidate_trajectories.emplace_back();
  auto & trajectory = candidates->candidate_trajectories.back();
  trajectory.header.stamp.sec = 1;
  trajectory.header.frame_id = "map";
  for (int index = 0; index <= 20; ++index) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose = before.pose;
    point.pose.position.x += index;
    point.longitudinal_velocity_mps = 2.0;
    trajectory.points.push_back(point);
  }
  std::atomic_store(
    &ego->autoware->getCandidateTrajectories.current_value,
    std::shared_ptr<const concealer::AutowareUniverse::CandidateTrajectories>(candidates));
  for (int frame = 1; frame <= 330; ++frame) {
    ego->holdBeforeEngage(frame / 30.0, 1.0 / 30.0);
  }
  const auto held = ego->getStatus();
  EXPECT_DOUBLE_EQ(held.time, 11.0);
  EXPECT_NEAR(held.pose.position.x, before.pose.position.x, 1e-9);
  EXPECT_NEAR(held.pose.position.y, before.pose.position.y, 1e-9);
  EXPECT_DOUBLE_EQ(held.action_status.twist.linear.x, 0.0);

  for (int frame = 1; frame <= 30; ++frame) {
    ego->update(11.0 + frame / 30.0, 1.0 / 30.0, true);
  }
  const auto moving = ego->getStatus();
  EXPECT_GT(moving.action_status.twist.linear.x, 0.0);
  EXPECT_GT(
    std::hypot(
      moving.pose.position.x - held.pose.position.x, moving.pose.position.y - held.pose.position.y),
    0.01);
}

INSTANTIATE_TEST_SUITE_P(
  InternalModels, HoldBeforeEngage,
  testing::Values("IDEAL_STEER_VEL", "IDEAL_STEER_ACC", "PERFECT_TRAJECTORY_TRACKER"));
