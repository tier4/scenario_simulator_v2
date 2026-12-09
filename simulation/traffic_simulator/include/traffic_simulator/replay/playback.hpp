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

#ifndef TRAFFIC_SIMULATOR__REPLAY__PLAYBACK_HPP_
#define TRAFFIC_SIMULATOR__REPLAY__PLAYBACK_HPP_

// How recorded data (a rosbag) is looked up and followed during a replay. There is one copy of it,
// used by the psim side (EgoBagReplayer, EgoEntitySimulation::replaySteeringAt,
// PerceptionReproducerSensor) and by the lockstep runner (recorded_ego, reproducer), so the two
// cannot drift apart. It knows nothing of ROS: samples are anything sorted by time, and the caller
// says how to read a time or a position out of one.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>

namespace traffic_simulator
{
namespace replay
{
inline auto lerp(const double a, const double b, const double t) -> double
{
  return a + (b - a) * t;
}

/// The two samples around a time, and how far between them the time is.
/// `previous == next` (and `ratio == 0`) where the time is before the first or after the last sample.
template <typename Iterator>
struct Bracket
{
  Iterator previous;
  Iterator next;
  double ratio;

  auto clamped() const -> bool { return previous == next; }
};

/// @param time_of  reads the integer time (nanoseconds) of a sample
/// @pre the range is not empty and is sorted by time
template <typename Iterator, typename TimeOf>
auto bracket(Iterator first, Iterator last, const std::int64_t time, TimeOf time_of)
  -> Bracket<Iterator>
{
  const auto upper = std::upper_bound(
    first, last, time, [&](const std::int64_t value, const auto & sample) {
      return value < static_cast<std::int64_t>(time_of(sample));
    });
  if (upper == first) {
    return {first, first, 0.0};
  }
  if (upper == last) {
    const auto back = std::prev(last);
    return {back, back, 0.0};
  }
  const auto previous = std::prev(upper);
  const auto previous_time = static_cast<std::int64_t>(time_of(*previous));
  const auto next_time = static_cast<std::int64_t>(time_of(*upper));
  return {
    previous, upper,
    static_cast<double>(time - previous_time) / static_cast<double>(next_time - previous_time)};
}

/// The sample nearest in time; the earlier one when the time is exactly in the middle.
/// @param time_of  reads the time (seconds, a double) of a sample
/// @pre the range is not empty and is sorted by time
template <typename Iterator, typename TimeOf>
auto nearestByTime(Iterator first, Iterator last, const double time, TimeOf time_of) -> Iterator
{
  const auto it = std::lower_bound(
    first, last, time, [&](const auto & sample, const double value) { return time_of(sample) < value; });
  if (it == last) {
    return std::prev(last);
  }
  if (it == first) {
    return first;
  }
  const auto previous = std::prev(it);
  return (time - time_of(*previous) <= time_of(*it) - time) ? previous : it;
}

/// The index of the sample nearest to (x, y) among [lo, hi), the first one on a tie.
///
/// The range can be restricted so that a caller keeps a monotonic playhead: on a self-overlapping
/// course (a rotary, a loop) the global nearest sample may belong to a far-away arc of the
/// recording, which would teleport the replayed objects.
/// @param position_of  gives the position (anything with `x` and `y`) of the sample at an index
template <typename PositionOf>
auto nearestByPosition(
  const std::size_t size, const double x, const double y, std::size_t lo, std::size_t hi,
  PositionOf position_of) -> std::size_t
{
  double min_distance_squared = std::numeric_limits<double>::max();
  hi = std::min(hi, size);
  lo = std::min(lo, hi > 0 ? hi - 1 : 0);
  std::size_t nearest = lo;
  for (std::size_t i = lo; i < hi; ++i) {
    const auto & position = position_of(i);
    const double dx = position.x - x;
    const double dy = position.y - y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared < min_distance_squared) {
      min_distance_squared = distance_squared;
      nearest = i;
    }
  }
  return nearest;
}

/// Where in a recorded ego's trajectory the replayed objects are taken from.
///
/// The first time it is the sample nearest the ego. While the ego is moving it follows the ego by
/// position, searching only a window around where it was and never going back. While the ego is
/// stopped it advances at the recording's own pace: pure position-following would freeze it while
/// the ego stands, so the recorded lead vehicle would never depart and the ego would never be
/// released (a deadlock). Advancing in recorded time replays the dwell -> departure sequence as
/// the real vehicle experienced it.
///
/// The window widths are in odometry samples (about 50 Hz: 50 back is about 1 s, 600 forward about
/// 12 s).
class Playhead
{
public:
  static constexpr std::size_t window_back = 50;
  static constexpr std::size_t window_forward = 600;
  static constexpr double stop_velocity_threshold = 0.5;  // [m/s]

  /// @param size         number of samples of the recorded ego trajectory
  /// @param time_at      gives the time (seconds) of the sample at an index
  /// @param position_at  gives the position (anything with `x` and `y`) of the sample at an index
  /// @param ego_speed    the ego's speed [m/s]
  /// @return the index the playhead is at
  template <typename TimeAt, typename PositionAt>
  auto advance(
    const std::size_t size, TimeAt time_at, PositionAt position_at, const double ego_x,
    const double ego_y, const double ego_speed, const double scenario_time) -> std::size_t
  {
    if (not index_) {
      index_ = nearestByPosition(
        size, ego_x, ego_y, 0, std::numeric_limits<std::size_t>::max(), position_at);
    } else if (ego_speed > stop_velocity_threshold) {
      anchor_.reset();
      const std::size_t lo = *index_ > window_back ? *index_ - window_back : 0;
      index_ = std::max(
        *index_, nearestByPosition(size, ego_x, ego_y, lo, *index_ + window_forward, position_at));
    } else {
      if (not anchor_) {
        anchor_ = Anchor{scenario_time, time_at(*index_)};
      }
      const double target_bag_time = anchor_->bag_time + (scenario_time - anchor_->scenario_time);
      while (*index_ + 1 < size && time_at(*index_ + 1) <= target_bag_time) {
        ++*index_;
      }
    }
    return *index_;
  }

  auto index() const -> const std::optional<std::size_t> & { return index_; }

  /// True while the ego is stopped and the playhead advances at the recording's pace.
  auto dwelling() const -> bool { return anchor_.has_value(); }

  /// The recorded time at which the current dwell began. Only while dwelling().
  auto dwellBagTime() const -> double { return anchor_->bag_time; }

  auto reset() -> void
  {
    index_.reset();
    anchor_.reset();
  }

private:
  struct Anchor
  {
    double scenario_time;
    double bag_time;
  };

  std::optional<std::size_t> index_;
  std::optional<Anchor> anchor_;
};
}  // namespace replay
}  // namespace traffic_simulator

#endif  // TRAFFIC_SIMULATOR__REPLAY__PLAYBACK_HPP_
