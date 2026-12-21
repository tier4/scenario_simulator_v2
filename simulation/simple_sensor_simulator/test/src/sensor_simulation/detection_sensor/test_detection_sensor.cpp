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

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <cmath>
#include <limits>
#include <simple_sensor_simulator/sensor_simulation/detection_sensor/detection_sensor.hpp>

struct DetectionSensorBaseTest : public simple_sensor_simulator::DetectionSensorBase,
                                 public testing::Test
{
  DetectionSensorBaseTest()
  : DetectionSensorBase(0.0, simulation_api_schema::DetectionSensorConfiguration())
  {
  }

  void update(
    const double, const std::vector<traffic_simulator_msgs::EntityStatus> &, const rclcpp::Time &,
    const std::vector<std::string> &) override
  {
  }

  // A pose rotated by the angle `pitch` around the y-axis. The normal vector of its plane is
  // (sin(pitch), 0, cos(pitch)).
  static auto makePose(const double x, const double y, const double z, const double pitch = 0.0)
  {
    geometry_msgs::Pose pose;
    pose.mutable_position()->set_x(x);
    pose.mutable_position()->set_y(y);
    pose.mutable_position()->set_z(z);
    pose.mutable_orientation()->set_x(0.0);
    pose.mutable_orientation()->set_y(std::sin(pitch / 2));
    pose.mutable_orientation()->set_z(0.0);
    pose.mutable_orientation()->set_w(std::cos(pitch / 2));
    return pose;
  }
};

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_notLowerThanEgoByMoreThanOneMeter)
{
  const auto ego_pose = makePose(0.0, 0.0, 0.0, M_PI / 6);

  // These entities are below the ego plane, but the plane is not evaluated for them.
  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(-10.0, 0.0, 0.0), ego_pose));
  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(-10.0, 0.0, -1.0), ego_pose));
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_levelEgo)
{
  const auto ego_pose = makePose(0.0, 0.0, 0.0);

  EXPECT_FALSE(isOnOrAboveEgoPlane(makePose(0.0, 0.0, -1.5), ego_pose));
  EXPECT_FALSE(isOnOrAboveEgoPlane(makePose(100.0, -100.0, -1.5), ego_pose));
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_tiltedEgo)
{
  // The normal vector of the ego plane is (1/2, 0, sqrt(3)/2).
  const auto ego_pose = makePose(1.0, 2.0, 3.0, M_PI / 6);

  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(11.0, 2.0, 1.0), ego_pose));
  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(11.0, -50.0, 1.0), ego_pose));
  EXPECT_FALSE(isOnOrAboveEgoPlane(makePose(-9.0, 2.0, 1.0), ego_pose));
  EXPECT_FALSE(isOnOrAboveEgoPlane(makePose(1.0, 2.0, 1.0), ego_pose));
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_onEgoPlane)
{
  // The ego plane is x = 0. The elements of the orientation are set directly because sin(pi / 4)
  // and cos(pi / 4) differ in the last digit, which tilts the plane slightly.
  auto ego_pose = makePose(0.0, 0.0, 0.0);
  ego_pose.mutable_orientation()->set_y(M_SQRT1_2);
  ego_pose.mutable_orientation()->set_w(M_SQRT1_2);

  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(0.0, 0.0, -5.0), ego_pose));
  EXPECT_TRUE(isOnOrAboveEgoPlane(makePose(0.1, 0.0, -5.0), ego_pose));
  EXPECT_FALSE(isOnOrAboveEgoPlane(makePose(-0.1, 0.0, -5.0), ego_pose));
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_egoPlaneIsUpdatedOnlyByLargeRotation)
{
  // This entity is below the level plane and above the planes of the two tilted poses.
  const auto entity_pose = makePose(100.0, 0.0, -2.0);

  EXPECT_FALSE(isOnOrAboveEgoPlane(entity_pose, makePose(0.0, 0.0, 0.0)));

  // The rotation from the pose of the current ego plane is below the threshold (0.04 rad).
  EXPECT_FALSE(isOnOrAboveEgoPlane(entity_pose, makePose(0.0, 0.0, 0.0, 0.03)));

  EXPECT_TRUE(isOnOrAboveEgoPlane(entity_pose, makePose(0.0, 0.0, 0.0, 0.05)));
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_zeroNormalVector)
{
  auto ego_pose = makePose(0.0, 0.0, 0.0);
  ego_pose.mutable_orientation()->set_w(0.0);

  EXPECT_THROW(isOnOrAboveEgoPlane(makePose(0.0, 0.0, -5.0), ego_pose), common::SimulationError);
}

TEST_F(DetectionSensorBaseTest, isOnOrAboveEgoPlane_egoPositionIsNaN)
{
  const auto nan = std::numeric_limits<double>::quiet_NaN();

  EXPECT_THROW(
    isOnOrAboveEgoPlane(makePose(0.0, 0.0, -5.0), makePose(nan, 0.0, 0.0)),
    common::SimulationError);
  EXPECT_THROW(
    isOnOrAboveEgoPlane(makePose(0.0, 0.0, -5.0), makePose(0.0, nan, 0.0)),
    common::SimulationError);
  EXPECT_THROW(
    isOnOrAboveEgoPlane(makePose(0.0, 0.0, -5.0), makePose(0.0, 0.0, nan)),
    common::SimulationError);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

namespace
{
auto makeStatus(
  const traffic_simulator_msgs::EntityType::Enum type,
  const traffic_simulator_msgs::EntitySubtype::Enum subtype)
{
  traffic_simulator_msgs::EntityStatus status;
  status.mutable_type()->set_type(type);
  status.mutable_subtype()->set_value(subtype);
  return status;
}

using Label = autoware_perception_msgs::msg::ObjectClassification;
}  // namespace

TEST(toObjectClassificationLabel, hazardSinceArchitectureType20260801)
{
  const auto status = makeStatus(
    traffic_simulator_msgs::EntityType::MISC_OBJECT, traffic_simulator_msgs::EntitySubtype::HAZARD);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20260801"),
    Label::HAZARD);
}

TEST(toObjectClassificationLabel, unknownBeforeArchitectureType20260801)
{
  const auto status = makeStatus(
    traffic_simulator_msgs::EntityType::MISC_OBJECT, traffic_simulator_msgs::EntitySubtype::HAZARD);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20250130"),
    Label::UNKNOWN);
}

TEST(toObjectClassificationLabel, animalSinceArchitectureType20260801)
{
  const auto status = makeStatus(
    traffic_simulator_msgs::EntityType::PEDESTRIAN, traffic_simulator_msgs::EntitySubtype::ANIMAL);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20260801"),
    Label::ANIMAL);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20250130"),
    Label::UNKNOWN);
}

TEST(toObjectClassificationLabel, unknownSubtypeStaysUnknown)
{
  const auto status = makeStatus(
    traffic_simulator_msgs::EntityType::MISC_OBJECT,
    traffic_simulator_msgs::EntitySubtype::UNKNOWN);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20260801"),
    Label::UNKNOWN);
}

TEST(toObjectClassificationLabel, otherSubtypesIgnoreArchitectureType)
{
  const auto status = makeStatus(
    traffic_simulator_msgs::EntityType::VEHICLE, traffic_simulator_msgs::EntitySubtype::TRUCK);
  EXPECT_EQ(
    simple_sensor_simulator::toObjectClassificationLabel(status, "awf/universe/20240605"),
    Label::TRUCK);
}
