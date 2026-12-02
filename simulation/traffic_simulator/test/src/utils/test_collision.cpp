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

#include <scenario_simulator_exception/exception.hpp>
#include <traffic_simulator/utils/collision.hpp>

#include "../helper_functions.hpp"

TEST(Collision, DifferentHeight)
{
  geometry_msgs::msg::Pose pose0;
  geometry_msgs::msg::Pose pose1 = makePose(makePoint(0.0, 0.0, 30.0));
  traffic_simulator_msgs::msg::BoundingBox box = makeSmallBoundingBox();
  EXPECT_FALSE(traffic_simulator::checkCollision2D(pose0, box, pose1, box));
}

TEST(Collision, SamePosition)
{
  geometry_msgs::msg::Pose pose0;
  geometry_msgs::msg::Pose pose1;
  traffic_simulator_msgs::msg::BoundingBox box = makeSmallBoundingBox();
  EXPECT_TRUE(traffic_simulator::checkCollision2D(pose0, box, pose1, box));
}

TEST(Collision, SameHeightNoCollision)
{
  geometry_msgs::msg::Pose pose0 = makePose(makePoint(0.0, 0.0, 30.0));
  geometry_msgs::msg::Pose pose1;
  traffic_simulator_msgs::msg::BoundingBox box = makeSmallBoundingBox();
  EXPECT_FALSE(traffic_simulator::checkCollision2D(pose0, box, pose1, box));
}

TEST(Collision, Touching)
{
  geometry_msgs::msg::Pose pose0;
  geometry_msgs::msg::Pose pose1 = makePose(makePoint(1.0, 1.0, 1.0));
  traffic_simulator_msgs::msg::BoundingBox box = makeSmallBoundingBox();
  EXPECT_TRUE(traffic_simulator::checkCollision2D(pose0, box, pose1, box));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
