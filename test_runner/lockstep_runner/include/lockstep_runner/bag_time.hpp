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

// The log time of a rosbag2 message, whichever rosbag2_storage the underlay has.
//
// rosbag2_storage::SerializedBagMessage::time_stamp (Humble) is recv_timestamp (with send_timestamp)
// from Jazzy on. The receive time is the one the runner has always used, so it is read from
// recv_timestamp when the member exists and from time_stamp otherwise.

#ifndef LOCKSTEP_RUNNER__BAG_TIME_HPP_
#define LOCKSTEP_RUNNER__BAG_TIME_HPP_

#include <cstdint>
#include <type_traits>
#include <utility>

namespace lockstep_runner
{
namespace bag_time_detail
{
template <typename T, typename = void>
struct has_recv_timestamp : std::false_type
{
};
template <typename T>
struct has_recv_timestamp<T, std::void_t<decltype(std::declval<T>().recv_timestamp)>>
: std::true_type
{
};
}  // namespace bag_time_detail

template <typename Message>
std::int64_t bag_log_time(const Message & message)
{
  if constexpr (bag_time_detail::has_recv_timestamp<Message>::value) {
    return message.recv_timestamp;
  } else {
    return message.time_stamp;
  }
}
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__BAG_TIME_HPP_
