// Copyright 2026 TIER IV, Inc.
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

#ifndef LOCKSTEP_RUNNER__BAG_MESSAGE_HPP_
#define LOCKSTEP_RUNNER__BAG_MESSAGE_HPP_

#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

// Reading a message of a bag (rosbag2's SerializedMessage) and its stamp as integer nanoseconds, as the
// planning replay executables do.
namespace lockstep_runner::bag_message
{
template <typename T>
T deserialize(const rclcpp::SerializedMessage & serialized)
{
  T message;
  rclcpp::Serialization<T>().deserialize_message(&serialized, &message);
  return message;
}

inline std::int64_t ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<std::int64_t>(t.sec) * 1'000'000'000LL + t.nanosec;
}
}  // namespace lockstep_runner::bag_message

#endif  // LOCKSTEP_RUNNER__BAG_MESSAGE_HPP_
