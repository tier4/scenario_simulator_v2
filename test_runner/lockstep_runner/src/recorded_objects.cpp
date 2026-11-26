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

// The replayer: recorded objects played back by scenario time, in process.
//
// Time follows simple_sensor_simulator's PerceptionReproducerSensor (time-based replay):
//   scenario_t = (log time - bag starting time) - replay_start_time
// where the log time is the bag's receive time (not the header stamp) and the starting time is the
// rosbag2 metadata's, i.e. the earliest log time over all topics. Messages before scenario time 0 are
// dropped, and at(t) returns the latest message with scenario_t <= t. Unlike the sensor, header stamps
// are left as recorded: the runner's ROS time is epoch + scenario_t, the axis the stamps are on.
// Times are integer nanoseconds here; the sensor compares double seconds, which can differ only on an
// exact tie.
//
// Only what is needed is read: the topic filter and a seek to the epoch skip the rest of the bag
// (mcap chunk indexes), and at(t) reads forward lazily up to the first message after t. No thread
// runs in the background, and the same calls return the same messages.

#include <lockstep_runner/seams.hpp>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace lockstep_runner
{
namespace
{
// rosbag2_storage::SerializedBagMessage::time_stamp (Humble) is recv_timestamp from Jazzy on, as in
// perception_reproducer_sensor.cpp.
template <typename T, typename = void>
struct has_recv_timestamp : std::false_type
{
};
template <typename T>
struct has_recv_timestamp<T, std::void_t<decltype(std::declval<T>().recv_timestamp)>>
: std::true_type
{
};
template <typename T>
Nanoseconds log_time(const T & message)
{
  if constexpr (has_recv_timestamp<T>::value) {
    return message.recv_timestamp;
  } else {
    return message.time_stamp;
  }
}

bool ends_with(const std::string & s, const std::string & suffix)
{
  return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

class Replayer : public RecordedObjects
{
public:
  using Message = autoware_perception_msgs::msg::TrackedObjects;

  explicit Replayer(const ReplayConfig & config) : topic_(config.topic)
  {
    if (!std::isfinite(config.replay_start_time) || config.replay_start_time < 0.0) {
      throw std::invalid_argument("replay_start_time must be a non-negative number of seconds");
    }
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = config.bag_path;
    // A bare .mcap has no metadata.yaml to detect the storage plugin from (as in the sensor).
    if (ends_with(config.bag_path, ".mcap")) {
      storage_options.storage_id = "mcap";
    }
    reader_.open(storage_options);
    const Nanoseconds starting_time = reader_.get_metadata().starting_time.time_since_epoch().count();
    epoch_ = starting_time + static_cast<Nanoseconds>(std::llround(config.replay_start_time * 1e9));

    const auto topics = reader_.get_all_topics_and_types();
    const bool has_topic = std::any_of(
      topics.begin(), topics.end(), [&](const auto & t) { return t.name == topic_; });
    if (!has_topic) {
      throw std::runtime_error("topic " + topic_ + " is not in " + config.bag_path);
    }
    rosbag2_storage::StorageFilter filter;
    filter.topics = {topic_};
    reader_.set_filter(filter);
    reader_.seek(epoch_);
  }

  Nanoseconds epoch() const override { return epoch_; }

  std::optional<Message> at(Nanoseconds scenario_t, const EgoState &) override
  {
    // Read until the latest message read is after scenario_t, so the one at or before it is final.
    while (!exhausted_ && (messages_.empty() || messages_.back().first <= scenario_t)) {
      read_next();
    }
    const auto after = std::upper_bound(
      messages_.begin(), messages_.end(), scenario_t,
      [](Nanoseconds t, const auto & m) { return t < m.first; });
    if (after == messages_.begin()) {
      return std::nullopt;
    }
    return std::prev(after)->second;
  }

private:
  void read_next()
  {
    while (reader_.has_next()) {
      const auto bag_message = reader_.read_next();
      if (bag_message->topic_name != topic_) {
        continue;
      }
      const Nanoseconds t = log_time(*bag_message) - epoch_;
      if (t < 0) {
        continue;
      }
      if (!messages_.empty() && t < messages_.back().first) {
        // The lazy read relies on log-time order (the mcap plugin reads in it).
        throw std::runtime_error("messages of " + topic_ + " are not in log-time order");
      }
      const rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
      Message message;
      serialization_.deserialize_message(&serialized, &message);
      messages_.emplace_back(t, std::move(message));
      return;
    }
    exhausted_ = true;
  }

  std::string topic_;
  rosbag2_cpp::Reader reader_;
  rclcpp::Serialization<Message> serialization_;
  Nanoseconds epoch_{0};
  std::vector<std::pair<Nanoseconds, Message>> messages_;  // scenario time, message
  bool exhausted_{false};
};
}  // namespace

std::unique_ptr<RecordedObjects> make_replayer(const ReplayConfig & config)
{
  return std::make_unique<Replayer>(config);
}

}  // namespace lockstep_runner
