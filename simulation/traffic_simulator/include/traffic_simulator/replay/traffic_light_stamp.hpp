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

#ifndef TRAFFIC_SIMULATOR__REPLAY__TRAFFIC_LIGHT_STAMP_HPP_
#define TRAFFIC_SIMULATOR__REPLAY__TRAFFIC_LIGHT_STAMP_HPP_

// The one rule for stamping a recorded traffic light message when it is played back; the psim side
// (TrafficLightBagStream) and the lockstep runner (recorded_traffic_signals, reproducer) both use it.
// Nothing is defined where autoware_perception_msgs has no TrafficLightGroupArray.

#if __has_include(<autoware_perception_msgs/msg/traffic_light_group_array.hpp>)
#define TRAFFIC_SIMULATOR_REPLAY_HAS_TRAFFIC_LIGHT_GROUP_ARRAY

#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <rclcpp/time.hpp>
#include <utility>

namespace traffic_simulator
{
namespace replay
{
/// The message gets the ROS time it is played back at, and a prediction keeps its lead over the
/// original stamp.
inline auto restampTrafficLightGroupArray(
  autoware_perception_msgs::msg::TrafficLightGroupArray message, const rclcpp::Time & ros_time)
  -> autoware_perception_msgs::msg::TrafficLightGroupArray
{
  const rclcpp::Time original_stamp(message.stamp);
  message.stamp = ros_time;
  // TrafficLightGroup.predictions exists only in the TIER IV autoware_perception_msgs fork.
  // Guard by header presence so this builds against upstream autowarefoundation msgs too.
#if __has_include(<autoware_perception_msgs/msg/predicted_traffic_light_state.hpp>)
  for (auto & group : message.traffic_light_groups) {
    for (auto & prediction : group.predictions) {
      const auto diff = rclcpp::Time(prediction.predicted_stamp) - original_stamp;
      prediction.predicted_stamp = ros_time + diff;
    }
  }
#else
  static_cast<void>(original_stamp);
#endif
  return message;
}
}  // namespace replay
}  // namespace traffic_simulator

#endif  // __has_include(<autoware_perception_msgs/msg/traffic_light_group_array.hpp>)

#endif  // TRAFFIC_SIMULATOR__REPLAY__TRAFFIC_LIGHT_STAMP_HPP_
