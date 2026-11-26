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

// The recorded ego for the preroll, as SSv2's traffic_simulator::EgoBagReplayer (pose, twist,
// acceleration) and EgoEntitySimulation::replaySteeringAt (steering) compute it:
//   - sample time = log time - bag starting time - replay_start_time, integer nanoseconds;
//   - every sample is kept, also those before scenario time 0;
//   - at t, each topic is interpolated linearly between the last sample at or before t and the next
//     one (orientation by tf2::Quaternion::slerp), and clamped to its first / last sample.
// SSv2 loads the whole bag. Here the reader seeks to a margin before the epoch, wide enough that each
// topic has a sample at or before scenario time 0 (so the clamp and the first interpolation see what
// SSv2 sees; the margin widens until it does or reaches the bag's start), and reads forward lazily.

#include <lockstep_runner/seams.hpp>

#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <array>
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

constexpr auto odometry_topic = "/localization/kinematic_state";
constexpr auto acceleration_topic = "/localization/acceleration";
constexpr auto steering_topic = "/vehicle/status/steering_status";

double lerp(double a, double b, double t) { return a + (b - a) * t; }

struct Odometry
{
  std::array<double, 3> position;
  tf2::Quaternion orientation;
  double vx, vy, wz;
};

// The samples of one topic in scenario time, and SSv2's lookup over them.
template <typename T>
struct Series
{
  bool present{false};
  std::vector<std::pair<Nanoseconds, T>> samples;

  // previous, next, ratio: next == previous at the clamps.
  struct Around
  {
    const T * previous;
    const T * next;
    double t;
  };
  Around around(Nanoseconds time) const
  {
    const auto upper = std::upper_bound(
      samples.begin(), samples.end(), time,
      [](Nanoseconds value, const auto & s) { return value < s.first; });
    if (upper == samples.begin()) return {&samples.front().second, &samples.front().second, 0.0};
    if (upper == samples.end()) return {&samples.back().second, &samples.back().second, 0.0};
    const auto & previous = *std::prev(upper);
    const double t =
      static_cast<double>(time - previous.first) / static_cast<double>(upper->first - previous.first);
    return {&previous.second, &upper->second, t};
  }
  bool past(Nanoseconds time) const { return !samples.empty() && samples.back().first > time; }
};

class Recorded : public RecordedEgo
{
public:
  explicit Recorded(const ReplayConfig & config)
  {
    if (!std::isfinite(config.replay_start_time) || config.replay_start_time < 0.0) {
      throw std::invalid_argument("replay_start_time must be a non-negative number of seconds");
    }
    // Widen the margin until every topic has a sample at or before scenario time 0, or the seek
    // reaches the bag's start (then everything SSv2 would load is here).
    for (Nanoseconds margin = 1'000'000'000;; margin *= 4) {
      open(config, margin);
      ensure(0);
      const bool covered = covers(odometry_) && covers(acceleration_) && covers(steering_);
      if (covered || seek_ <= starting_time_) break;
    }
    if (odometry_.samples.empty()) {
      throw std::runtime_error(std::string("no ") + odometry_topic + " message in " + config.bag_path);
    }
  }

  std::optional<EgoState> at(Nanoseconds scenario_t) override
  {
    ensure(scenario_t);
    if (odometry_.samples.empty()) return std::nullopt;
    EgoState state;
    {
      const auto a = odometry_.around(scenario_t);
      const auto & p = *a.previous;
      const auto & n = *a.next;
      if (a.previous == a.next) {
        state.x = p.position[0], state.y = p.position[1], state.z = p.position[2];
        state.yaw = yaw(p.orientation);
        state.longitudinal_velocity = p.vx, state.lateral_velocity = p.vy, state.yaw_rate = p.wz;
      } else {
        state.x = lerp(p.position[0], n.position[0], a.t);
        state.y = lerp(p.position[1], n.position[1], a.t);
        state.z = lerp(p.position[2], n.position[2], a.t);
        state.yaw = yaw(p.orientation.slerp(n.orientation, a.t));
        state.longitudinal_velocity = lerp(p.vx, n.vx, a.t);
        state.lateral_velocity = lerp(p.vy, n.vy, a.t);
        state.yaw_rate = lerp(p.wz, n.wz, a.t);
      }
    }
    if (!acceleration_.samples.empty()) {
      const auto a = acceleration_.around(scenario_t);
      state.longitudinal_acceleration =
        a.previous == a.next ? *a.previous : lerp(*a.previous, *a.next, a.t);
    }
    if (!steering_.samples.empty()) {
      const auto a = steering_.around(scenario_t);
      state.steering_angle = a.previous == a.next ? *a.previous : lerp(*a.previous, *a.next, a.t);
    }
    return state;
  }

  bool has_steering() const override { return steering_.present; }

private:
  static double yaw(const tf2::Quaternion & q)
  {
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
  }

  template <typename T>
  bool covers(const Series<T> & s) const
  {
    return !s.present || (!s.samples.empty() && s.samples.front().first <= 0);
  }

  void open(const ReplayConfig & config, Nanoseconds margin)
  {
    reader_ = std::make_unique<rosbag2_cpp::Reader>();
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = config.bag_path;
    const auto & path = config.bag_path;
    if (path.size() >= 5 && path.compare(path.size() - 5, 5, ".mcap") == 0) {
      storage_options.storage_id = "mcap";
    }
    reader_->open(storage_options);
    starting_time_ = reader_->get_metadata().starting_time.time_since_epoch().count();
    epoch_ = starting_time_ + static_cast<Nanoseconds>(std::llround(config.replay_start_time * 1e9));

    odometry_ = {}, acceleration_ = {}, steering_ = {};
    rosbag2_storage::StorageFilter filter;
    for (const auto & topic : reader_->get_all_topics_and_types()) {
      if (topic.name == odometry_topic) odometry_.present = true;
      if (topic.name == acceleration_topic) acceleration_.present = true;
      if (topic.name == steering_topic) steering_.present = true;
    }
    if (!odometry_.present) {
      throw std::runtime_error(std::string("topic ") + odometry_topic + " is not in " + path);
    }
    for (const auto * topic : {odometry_topic, acceleration_topic, steering_topic}) {
      filter.topics.emplace_back(topic);
    }
    reader_->set_filter(filter);
    seek_ = std::max(starting_time_, epoch_ - margin);
    reader_->seek(seek_);
    exhausted_ = false;
  }

  // Read until every present topic has a sample after time (or the bag ends).
  void ensure(Nanoseconds time)
  {
    while (!exhausted_ && !(odometry_.past(time) && (!acceleration_.present || acceleration_.past(time)) &&
                            (!steering_.present || steering_.past(time)))) {
      read_next();
    }
  }

  void read_next()
  {
    if (!reader_->has_next()) {
      exhausted_ = true;
      return;
    }
    const auto m = reader_->read_next();
    const Nanoseconds t = log_time(*m) - epoch_;
    const rclcpp::SerializedMessage serialized(*m->serialized_data);
    if (m->topic_name == odometry_topic) {
      nav_msgs::msg::Odometry o;
      odometry_serialization_.deserialize_message(&serialized, &o);
      const auto & p = o.pose.pose;
      push(
        odometry_, t,
        Odometry{
          {p.position.x, p.position.y, p.position.z},
          tf2::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
          o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z});
    } else if (m->topic_name == acceleration_topic) {
      geometry_msgs::msg::AccelWithCovarianceStamped a;
      acceleration_serialization_.deserialize_message(&serialized, &a);
      push(acceleration_, t, a.accel.accel.linear.x);
    } else if (m->topic_name == steering_topic) {
      autoware_vehicle_msgs::msg::SteeringReport s;
      steering_serialization_.deserialize_message(&serialized, &s);
      push(steering_, t, static_cast<double>(s.steering_tire_angle));
    }
  }

  template <typename T>
  static void push(Series<T> & s, Nanoseconds t, T value)
  {
    // SSv2 stable-sorts after loading; the lazy read needs the mcap plugin's log-time order instead.
    if (!s.samples.empty() && t < s.samples.back().first) {
      throw std::runtime_error("recorded ego samples are not in log-time order");
    }
    s.samples.emplace_back(t, std::move(value));
  }

  std::unique_ptr<rosbag2_cpp::Reader> reader_;
  rclcpp::Serialization<nav_msgs::msg::Odometry> odometry_serialization_;
  rclcpp::Serialization<geometry_msgs::msg::AccelWithCovarianceStamped> acceleration_serialization_;
  rclcpp::Serialization<autoware_vehicle_msgs::msg::SteeringReport> steering_serialization_;
  Nanoseconds starting_time_{0};
  Nanoseconds epoch_{0};
  Nanoseconds seek_{0};
  bool exhausted_{false};
  Series<Odometry> odometry_;
  Series<double> acceleration_;
  Series<double> steering_;
};
}  // namespace

std::unique_ptr<RecordedEgo> make_recorded_ego(const ReplayConfig & config)
{
  return std::make_unique<Recorded>(config);
}

}  // namespace lockstep_runner
