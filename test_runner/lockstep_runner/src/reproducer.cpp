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

// The reproducer: recorded objects played back by the ego's position, in process. A copy of
// simple_sensor_simulator's PerceptionReproducerSensor::updatePositionBased (SSv2 31b054ea3) and of
// what it relies on (loadAllBagData's time axis, TFStreamFromOdometry::findNearestIndex,
// BagStreamBase::nearestIndex, TrafficLightBagStream::publishWithTimestampFix). Differences: the
// header stamps of the objects are left as recorded (the runner restamps them), the governing-signal
// filter is not applied (psim's sim.sh passes replay_filter_signals_to_driven_lanes:=false), and the
// TF / marker / occupancy grid / trajectory outputs are not made.
//
// Reading: the odometry from scenario time 0 to the end of the bag is read at construction (the
// first frame searches all of it, as the sensor does); objects and signals are read lazily, up to
// the first message at or after the time asked for.

#include <lockstep_runner/seams.hpp>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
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
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;
using nav_msgs::msg::Odometry;

constexpr const char * ODOMETRY_TOPIC = "/localization/kinematic_state";
constexpr const char * SIGNALS_TOPIC = "/perception/traffic_light_recognition/traffic_signals";
constexpr size_t PLAYHEAD_WINDOW_BACK = 50;
constexpr size_t PLAYHEAD_WINDOW_FORWARD = 600;
constexpr double STOP_VELOCITY_THRESHOLD = 0.5;  // [m/s]
// Read a little before the epoch: the sensor's cut is in double seconds, the epoch in integer ns.
constexpr Nanoseconds SEEK_MARGIN_NS = 1'000'000;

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

builtin_interfaces::msg::Time to_time(Nanoseconds ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1'000'000'000);
  t.nanosec = static_cast<uint32_t>(ns % 1'000'000'000);
  return t;
}

Nanoseconds to_ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<Nanoseconds>(t.sec) * 1'000'000'000 + t.nanosec;
}

// One topic of the bag on the sensor's time axis: shifted_time_s = (log - starting) seconds - start.
// rclcpp::Duration::seconds() divides the nanoseconds by 1e9 as a double.
template <typename Message>
class Stream
{
public:
  Stream(const ReplayConfig & config, const std::string & topic, Nanoseconds starting_time, Nanoseconds epoch)
  : topic_(topic), starting_time_(starting_time), start_time_s_(config.replay_start_time)
  {
    rosbag2_storage::StorageOptions options;
    options.uri = config.bag_path;
    if (ends_with(config.bag_path, ".mcap")) options.storage_id = "mcap";
    reader_.open(options);
    const auto topics = reader_.get_all_topics_and_types();
    present_ = std::any_of(topics.begin(), topics.end(), [&](const auto & t) { return t.name == topic_; });
    if (!present_) {
      exhausted_ = true;
      return;
    }
    rosbag2_storage::StorageFilter filter;
    filter.topics = {topic_};
    reader_.set_filter(filter);
    reader_.seek(epoch - SEEK_MARGIN_NS);
  }

  bool present() const { return present_; }

  // Reads until a message at or after t has been read (or the bag ends).
  void read_until(double t)
  {
    while (!exhausted_ && (data_.empty() || data_.back().first < t)) read_next();
  }

  void read_all()
  {
    while (!exhausted_) read_next();
  }

  // BagStreamBase::nearestIndex over what has been read; call read_until(t) first.
  size_t nearest_index(double t) const
  {
    const auto it = std::lower_bound(
      data_.begin(), data_.end(), t, [](const auto & e, double v) { return e.first < v; });
    if (it == data_.end()) return data_.size() - 1;
    if (it == data_.begin()) return 0;
    const auto prev = std::prev(it);
    return (t - prev->first <= it->first - t) ? static_cast<size_t>(prev - data_.begin())
                                              : static_cast<size_t>(it - data_.begin());
  }

  const std::vector<std::pair<double, Message>> & data() const { return data_; }

private:
  void read_next()
  {
    while (reader_.has_next()) {
      const auto bag_message = reader_.read_next();
      if (bag_message->topic_name != topic_) continue;
      const double t =
        static_cast<double>(log_time(*bag_message) - starting_time_) / 1e9 - start_time_s_;
      if (t < 0.0) continue;
      if (!data_.empty() && t < data_.back().first) {
        throw std::runtime_error("messages of " + topic_ + " are not in log-time order");
      }
      const rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
      Message message;
      serialization_.deserialize_message(&serialized, &message);
      data_.emplace_back(t, std::move(message));
      return;
    }
    exhausted_ = true;
  }

  std::string topic_;
  Nanoseconds starting_time_;
  double start_time_s_;
  rosbag2_cpp::Reader reader_;
  rclcpp::Serialization<Message> serialization_;
  std::vector<std::pair<double, Message>> data_;
  bool present_{false};
  bool exhausted_{false};
};

class ReproducerImpl : public Reproducer
{
public:
  explicit ReproducerImpl(const ReplayConfig & config)
  : starting_time_(read_starting_time(config)),
    epoch_(starting_time_ + static_cast<Nanoseconds>(std::llround(config.replay_start_time * 1e9))),
    odometry_(config, ODOMETRY_TOPIC, starting_time_, epoch_),
    objects_(config, config.topic, starting_time_, epoch_),
    signals_(config, SIGNALS_TOPIC, starting_time_, epoch_)
  {
    if (!std::isfinite(config.replay_start_time) || config.replay_start_time < 0.0) {
      throw std::invalid_argument("replay_start_time must be a non-negative number of seconds");
    }
    odometry_.read_all();
    if (odometry_.data().empty()) {
      throw std::runtime_error(std::string("no ") + ODOMETRY_TOPIC + " after scenario time 0 in " + config.bag_path);
    }
  }

  Nanoseconds epoch() const override { return epoch_; }

  std::optional<TrackedObjects> at(Nanoseconds scenario_t, const EgoState & ego) override
  {
    if (last_t_ && scenario_t < *last_t_) {
      throw std::invalid_argument("the reproducer's scenario time went back");
    }
    const double t = static_cast<double>(scenario_t) * 1e-9;
    if (scenario_t < 0) {
      // The sensor's seeding before the scenario starts: the objects nearest time 0.
      return nearest_objects(0.0);
    }
    if (!last_t_ || scenario_t != *last_t_) {
      last_t_ = scenario_t;
      move_playhead(t, ego);
      const double target = odometry_.data()[*playhead_].first;
      objects_index_ = find_nearest(objects_, target);
      signals_index_ = find_nearest(signals_, target);
      ros_time_ = epoch_ + scenario_t;
    }
    if (!objects_index_) return std::nullopt;
    return objects_.data()[*objects_index_].second;
  }

  std::optional<TrafficLightGroupArray> traffic_signals() const override
  {
    if (!signals_index_) return std::nullopt;
    auto message = signals_.data()[*signals_index_].second;
    const Nanoseconds original = to_ns(message.stamp);
    message.stamp = to_time(ros_time_);
    for (auto & group : message.traffic_light_groups) {
      for (auto & prediction : group.predictions) {
        prediction.predicted_stamp = to_time(ros_time_ + (to_ns(prediction.predicted_stamp) - original));
      }
    }
    return message;
  }

  double playhead_time() const override
  {
    return playhead_ ? odometry_.data()[*playhead_].first : std::numeric_limits<double>::quiet_NaN();
  }

  size_t playhead_index() const override { return playhead_.value_or(0); }

private:
  static Nanoseconds read_starting_time(const ReplayConfig & config)
  {
    rosbag2_storage::StorageOptions options;
    options.uri = config.bag_path;
    if (ends_with(config.bag_path, ".mcap")) options.storage_id = "mcap";
    rosbag2_cpp::Reader reader;
    reader.open(options);
    return reader.get_metadata().starting_time.time_since_epoch().count();
  }

  // TFStreamFromOdometry::findNearestIndex.
  size_t find_nearest_sample(double x, double y, size_t lo, size_t hi) const
  {
    const auto & data = odometry_.data();
    double min_dist_sq = std::numeric_limits<double>::max();
    hi = std::min(hi, data.size());
    lo = std::min(lo, hi > 0 ? hi - 1 : 0);
    size_t nearest = lo;
    for (size_t i = lo; i < hi; ++i) {
      const auto & p = data[i].second.pose.pose.position;
      const double dx = p.x - x;
      const double dy = p.y - y;
      const double d = dx * dx + dy * dy;
      if (d < min_dist_sq) {
        min_dist_sq = d;
        nearest = i;
      }
    }
    return nearest;
  }

  // updatePositionBased's playhead.
  void move_playhead(double t, const EgoState & ego)
  {
    const double speed = std::hypot(ego.longitudinal_velocity, ego.lateral_velocity);
    if (!playhead_) {
      playhead_ = find_nearest_sample(ego.x, ego.y, 0, std::numeric_limits<size_t>::max());
    } else if (speed > STOP_VELOCITY_THRESHOLD) {
      dwell_anchor_.reset();
      const size_t lo = *playhead_ > PLAYHEAD_WINDOW_BACK ? *playhead_ - PLAYHEAD_WINDOW_BACK : 0;
      playhead_ = std::max(*playhead_, find_nearest_sample(ego.x, ego.y, lo, *playhead_ + PLAYHEAD_WINDOW_FORWARD));
    } else {
      const auto & data = odometry_.data();
      if (!dwell_anchor_) dwell_anchor_ = std::make_pair(t, data[*playhead_].first);
      const double target = dwell_anchor_->second + (t - dwell_anchor_->first);
      while (*playhead_ + 1 < data.size() && data[*playhead_ + 1].first <= target) ++*playhead_;
    }
  }

  template <typename Message>
  static std::optional<size_t> find_nearest(Stream<Message> & stream, double t)
  {
    stream.read_until(t);
    if (stream.data().empty()) return std::nullopt;
    return stream.nearest_index(t);
  }

  std::optional<TrackedObjects> nearest_objects(double t)
  {
    const auto index = find_nearest(objects_, t);
    if (!index) return std::nullopt;
    return objects_.data()[*index].second;
  }

  Nanoseconds starting_time_;
  Nanoseconds epoch_;
  Stream<Odometry> odometry_;
  Stream<TrackedObjects> objects_;
  Stream<TrafficLightGroupArray> signals_;
  std::optional<size_t> playhead_;
  std::optional<std::pair<double, double>> dwell_anchor_;  // scenario time, bag time
  std::optional<Nanoseconds> last_t_;
  std::optional<size_t> objects_index_, signals_index_;
  Nanoseconds ros_time_{0};
};
}  // namespace

std::unique_ptr<Reproducer> make_reproducer(const ReplayConfig & config)
{
  return std::make_unique<ReproducerImpl>(config);
}

}  // namespace lockstep_runner
