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

// Recorded traffic signals, played back as simple_sensor_simulator's PerceptionReproducerSensor does
// (TrafficLightBagStream::publishUpTo, time-based replay):
//   - scenario time = log time - bag starting time - replay_start_time; messages before 0 dropped;
//   - take_up_to(t) hands over every not yet handed message with scenario time <= t, oldest first;
//   - stamps: stamp = ROS time of the publishing frame (epoch + t), predictions' predicted_stamp keep
//     their offset from the original stamp (publishWithTimestampFix).
// The stamp rule is in one function (restamp) so it can be changed alone.
// Reads only what is needed: topic filter, seek to the epoch, lazy forward reading.
// A message this build's type cannot read (a bag recorded with an older TrafficLightGroupArray, without
// predictions) is skipped with a warning, as T4Scene's bag reader (t4scene_generation) skips it: the
// window runs without those signals instead of failing.

#include <lockstep_runner/seams.hpp>
#include <traffic_simulator/replay/traffic_light_stamp.hpp>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>

#include <iostream>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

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

constexpr auto signals_topic = "/perception/traffic_light_recognition/traffic_signals";

using Message = autoware_perception_msgs::msg::TrafficLightGroupArray;

// The message is stamped with the ROS time it is published at, and a prediction keeps its lead over
// the original stamp. The rule is shared with the psim side (traffic_simulator/replay).
void restamp(Message & message, Nanoseconds ros_time)
{
  message = traffic_simulator::replay::restampTrafficLightGroupArray(
    std::move(message), rclcpp::Time(ros_time));
}

class Signals : public RecordedTrafficSignals
{
public:
  explicit Signals(const ReplayConfig & config)
  {
    if (!std::isfinite(config.replay_start_time) || config.replay_start_time < 0.0) {
      throw std::invalid_argument("replay_start_time must be a non-negative number of seconds");
    }
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = config.bag_path;
    const auto & path = config.bag_path;
    if (path.size() >= 5 && path.compare(path.size() - 5, 5, ".mcap") == 0) {
      storage_options.storage_id = "mcap";
    }
    reader_.open(storage_options);
    epoch_ = reader_.get_metadata().starting_time.time_since_epoch().count() +
             static_cast<Nanoseconds>(std::llround(config.replay_start_time * 1e9));
    bool present = false;
    for (const auto & topic : reader_.get_all_topics_and_types()) {
      present = present || topic.name == signals_topic;
    }
    exhausted_ = !present;
    if (present) {
      rosbag2_storage::StorageFilter filter;
      filter.topics = {signals_topic};
      reader_.set_filter(filter);
      reader_.seek(epoch_);
    }
  }

  Nanoseconds epoch() const override { return epoch_; }

  std::vector<Message> take_up_to(Nanoseconds scenario_t) override
  {
    std::vector<Message> due;
    while (true) {
      if (!pending_) read_next();
      if (!pending_ || pending_->first > scenario_t) break;
      due.push_back(std::move(pending_->second));
      pending_.reset();
      restamp(due.back(), epoch_ + scenario_t);
    }
    return due;
  }

private:
  void read_next()
  {
    if (exhausted_) return;
    while (reader_.has_next()) {
      const auto m = reader_.read_next();
      if (m->topic_name != signals_topic) continue;
      const Nanoseconds t = log_time(*m) - epoch_;
      if (t < 0) continue;
      if (t < last_) throw std::runtime_error("traffic signals are not in log-time order");
      last_ = t;
      const rclcpp::SerializedMessage serialized(*m->serialized_data);
      Message message;
      try {
        serialization_.deserialize_message(&serialized, &message);
      } catch (const std::runtime_error & error) {
        if (skipped_++ == 0) {
          std::cerr << "lockstep_runner: skipped unreadable messages on " << signals_topic << " ("
                    << error.what() << "); the window runs without them" << std::endl;
        }
        continue;
      }
      pending_.emplace(t, std::move(message));
      return;
    }
    exhausted_ = true;
    if (skipped_ > 0) {
      std::cerr << "lockstep_runner: skipped " << skipped_ << " unreadable messages on " << signals_topic
                << std::endl;
    }
  }

  rosbag2_cpp::Reader reader_;
  rclcpp::Serialization<Message> serialization_;
  Nanoseconds epoch_{0};
  Nanoseconds last_{0};
  bool exhausted_{false};
  std::size_t skipped_{0};
  std::optional<std::pair<Nanoseconds, Message>> pending_;  // the next message, read ahead
};
}  // namespace

std::unique_ptr<RecordedTrafficSignals> make_recorded_traffic_signals(const ReplayConfig & config)
{
  return std::make_unique<Signals>(config);
}

}  // namespace lockstep_runner
