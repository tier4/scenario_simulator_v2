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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <traffic_simulator/replay/playback.hpp>
#include <utility>
#include <vector>

namespace
{
namespace replay = traffic_simulator::replay;

struct Point
{
  double x, y;
};

// The lookups as they were written inline in the psim side before they were shared
// (EgoBagReplayer::interpolate, BagStreamBase::nearestIndex, TFStreamFromOdometry::findNearestIndex,
// PerceptionReproducerSensor::updatePositionBased). The shared ones must agree with them exactly.
namespace reference
{
struct Around
{
  std::size_t previous, next;
  double ratio;
};

auto around(const std::vector<std::pair<std::int64_t, double>> & samples, std::int64_t time_ns)
  -> Around
{
  const auto upper = std::upper_bound(
    samples.begin(), samples.end(), time_ns,
    [](std::int64_t value, const auto & element) { return value < element.first; });
  if (upper == samples.begin()) return {0, 0, 0.0};
  if (upper == samples.end()) return {samples.size() - 1, samples.size() - 1, 0.0};
  const auto & previous = *std::prev(upper);
  const auto t = static_cast<double>(time_ns - previous.first) /
                 static_cast<double>(upper->first - previous.first);
  return {
    static_cast<std::size_t>(std::prev(upper) - samples.begin()),
    static_cast<std::size_t>(upper - samples.begin()), t};
}

auto nearestIndex(const std::vector<std::pair<double, int>> & data, double target_time_s)
  -> std::size_t
{
  const auto it = std::lower_bound(
    data.begin(), data.end(), target_time_s,
    [](const std::pair<double, int> & elem, double val) { return elem.first < val; });
  if (it == data.end()) {
    return data.size() - 1;
  }
  if (it == data.begin()) {
    return 0;
  }
  const auto prev = std::prev(it);
  const std::size_t prev_idx = static_cast<std::size_t>(prev - data.begin());
  const std::size_t curr_idx = static_cast<std::size_t>(it - data.begin());
  return (target_time_s - prev->first <= it->first - target_time_s) ? prev_idx : curr_idx;
}

auto findNearestIndex(
  const std::vector<std::pair<double, Point>> & data, double x, double y, std::size_t lo = 0,
  std::size_t hi = std::numeric_limits<std::size_t>::max()) -> std::size_t
{
  double min_dist_sq = std::numeric_limits<double>::max();
  hi = std::min(hi, data.size());
  lo = std::min(lo, hi > 0 ? hi - 1 : 0);
  std::size_t nearest = lo;
  for (std::size_t i = lo; i < hi; ++i) {
    const auto & pos = data[i].second;
    const double dx = pos.x - x;
    const double dy = pos.y - y;
    const double dist_sq = dx * dx + dy * dy;
    if (dist_sq < min_dist_sq) {
      min_dist_sq = dist_sq;
      nearest = i;
    }
  }
  return nearest;
}

struct Playhead
{
  std::optional<std::size_t> playhead_;
  struct DwellAnchor
  {
    double scenario_time, bag_time;
  };
  std::optional<DwellAnchor> dwell_anchor_;

  auto update(
    const std::vector<std::pair<double, Point>> & odometry, double x, double y, double ego_speed,
    double current_scenario_time) -> std::size_t
  {
    constexpr std::size_t playhead_window_back_ = 50;
    constexpr std::size_t playhead_window_forward_ = 600;
    constexpr double stop_velocity_threshold_ = 0.5;
    if (not playhead_) {
      playhead_ = findNearestIndex(odometry, x, y);
    } else if (ego_speed > stop_velocity_threshold_) {
      dwell_anchor_.reset();
      const std::size_t lo = *playhead_ > playhead_window_back_ ? *playhead_ - playhead_window_back_ : 0;
      playhead_ = std::max(
        *playhead_, findNearestIndex(odometry, x, y, lo, *playhead_ + playhead_window_forward_));
    } else {
      if (not dwell_anchor_) {
        dwell_anchor_ = {current_scenario_time, odometry[*playhead_].first};
      }
      const double target_bag_time =
        dwell_anchor_->bag_time + (current_scenario_time - dwell_anchor_->scenario_time);
      while (*playhead_ + 1 < odometry.size() && odometry[*playhead_ + 1].first <= target_bag_time) {
        ++*playhead_;
      }
    }
    return *playhead_;
  }
};
}  // namespace reference

TEST(ReplayPlayback, LerpIsTheLinearInterpolation)
{
  EXPECT_DOUBLE_EQ(replay::lerp(2.0, 6.0, 0.0), 2.0);
  EXPECT_DOUBLE_EQ(replay::lerp(2.0, 6.0, 1.0), 6.0);
  EXPECT_DOUBLE_EQ(replay::lerp(2.0, 6.0, 0.25), 3.0);
}

TEST(ReplayPlayback, BracketClampsBeforeTheFirstAndAfterTheLastSample)
{
  const std::vector<std::pair<std::int64_t, double>> samples{{10, 1.0}, {20, 2.0}, {40, 4.0}};
  const auto time_of = [](const auto & s) { return s.first; };

  const auto before = replay::bracket(samples.begin(), samples.end(), 5, time_of);
  EXPECT_TRUE(before.clamped());
  EXPECT_EQ(before.previous, samples.begin());
  EXPECT_EQ(before.ratio, 0.0);

  const auto after = replay::bracket(samples.begin(), samples.end(), 40, time_of);
  EXPECT_TRUE(after.clamped());
  EXPECT_EQ(after.previous, std::prev(samples.end()));

  const auto inside = replay::bracket(samples.begin(), samples.end(), 30, time_of);
  EXPECT_FALSE(inside.clamped());
  EXPECT_EQ(inside.previous->first, 20);
  EXPECT_EQ(inside.next->first, 40);
  EXPECT_DOUBLE_EQ(inside.ratio, 0.5);
}

TEST(ReplayPlayback, BracketAtASampleTimeTakesThatSampleAsPrevious)
{
  const std::vector<std::pair<std::int64_t, double>> samples{{10, 1.0}, {20, 2.0}, {40, 4.0}};
  const auto b = replay::bracket(
    samples.begin(), samples.end(), 20, [](const auto & s) { return s.first; });
  EXPECT_EQ(b.previous->first, 20);
  EXPECT_EQ(b.next->first, 40);
  EXPECT_EQ(b.ratio, 0.0);
}

TEST(ReplayPlayback, BracketAgreesWithTheInlineVersionOnRandomInput)
{
  std::mt19937_64 random(1);
  for (int round = 0; round < 200; ++round) {
    std::vector<std::pair<std::int64_t, double>> samples;
    std::int64_t t = static_cast<std::int64_t>(random() % 1000) - 500;
    const int n = 1 + static_cast<int>(random() % 30);
    for (int i = 0; i < n; ++i) {
      samples.emplace_back(t, 0.0);
      t += 1 + static_cast<std::int64_t>(random() % 100);
    }
    for (int k = 0; k < 50; ++k) {
      const std::int64_t time = static_cast<std::int64_t>(random() % 4000) - 1000;
      const auto expected = reference::around(samples, time);
      const auto actual = replay::bracket(
        samples.begin(), samples.end(), time, [](const auto & s) { return s.first; });
      ASSERT_EQ(static_cast<std::size_t>(actual.previous - samples.begin()), expected.previous);
      ASSERT_EQ(static_cast<std::size_t>(actual.next - samples.begin()), expected.next);
      ASSERT_EQ(actual.ratio, expected.ratio);  // the same arithmetic: bit for bit
    }
  }
}

TEST(ReplayPlayback, NearestByTimePrefersTheEarlierOneOnATie)
{
  const std::vector<std::pair<double, int>> data{{0.0, 0}, {1.0, 1}, {3.0, 2}};
  const auto time_of = [](const auto & s) { return s.first; };
  EXPECT_EQ(replay::nearestByTime(data.begin(), data.end(), 2.0, time_of) - data.begin(), 1);
  EXPECT_EQ(replay::nearestByTime(data.begin(), data.end(), 2.1, time_of) - data.begin(), 2);
  EXPECT_EQ(replay::nearestByTime(data.begin(), data.end(), -5.0, time_of) - data.begin(), 0);
  EXPECT_EQ(replay::nearestByTime(data.begin(), data.end(), 99.0, time_of) - data.begin(), 2);
}

TEST(ReplayPlayback, NearestByTimeAgreesWithTheInlineVersionOnRandomInput)
{
  std::mt19937_64 random(2);
  std::uniform_real_distribution<double> step(0.001, 0.05);
  for (int round = 0; round < 200; ++round) {
    std::vector<std::pair<double, int>> data;
    double t = 0.0;
    const int n = 1 + static_cast<int>(random() % 100);
    for (int i = 0; i < n; ++i) {
      data.emplace_back(t, i);
      t += step(random);
    }
    std::uniform_real_distribution<double> target(-1.0, t + 1.0);
    for (int k = 0; k < 50; ++k) {
      const double value = target(random);
      ASSERT_EQ(
        static_cast<std::size_t>(
          replay::nearestByTime(data.begin(), data.end(), value, [](const auto & s) { return s.first; }) -
          data.begin()),
        reference::nearestIndex(data, value));
    }
  }
}

TEST(ReplayPlayback, NearestByPositionRespectsTheRangeAndTheFirstOnATie)
{
  const std::vector<Point> p{{0, 0}, {1, 0}, {2, 0}, {1, 0}};
  const auto at = [&](std::size_t i) -> const Point & { return p[i]; };
  const auto max = std::numeric_limits<std::size_t>::max();
  EXPECT_EQ(replay::nearestByPosition(p.size(), 1.0, 0.0, 0, max, at), 1u);  // 1 and 3 tie: the first
  EXPECT_EQ(replay::nearestByPosition(p.size(), 1.0, 0.0, 2, max, at), 3u);  // restricted to [2, 4)
  EXPECT_EQ(replay::nearestByPosition(p.size(), 0.0, 0.0, 10, max, at), 3u);  // lo clamped to hi - 1
  EXPECT_EQ(replay::nearestByPosition(0, 0.0, 0.0, 0, max, at), 0u);          // nothing to search
}

TEST(ReplayPlayback, NearestByPositionAgreesWithTheInlineVersionOnRandomInput)
{
  std::mt19937_64 random(3);
  std::uniform_real_distribution<double> coordinate(-50.0, 50.0);
  for (int round = 0; round < 100; ++round) {
    std::vector<std::pair<double, Point>> data;
    const int n = 1 + static_cast<int>(random() % 300);
    for (int i = 0; i < n; ++i) data.push_back({i * 0.02, {coordinate(random), coordinate(random)}});
    for (int k = 0; k < 30; ++k) {
      const double x = coordinate(random), y = coordinate(random);
      const std::size_t lo = random() % (n + 5), hi = random() % (n + 700);
      ASSERT_EQ(
        replay::nearestByPosition(
          data.size(), x, y, lo, hi, [&](std::size_t i) -> const Point & { return data[i].second; }),
        reference::findNearestIndex(data, x, y, lo, hi));
    }
  }
}

TEST(ReplayPlayback, PlayheadAgreesWithTheInlineStateMachineOnARandomDrive)
{
  std::mt19937_64 random(4);
  std::uniform_real_distribution<double> noise(-0.5, 0.5);
  for (int round = 0; round < 30; ++round) {
    // A recorded ego driving a loop, with a stop in the middle of it.
    std::vector<std::pair<double, Point>> odometry;
    double s = 0.0;
    for (int i = 0; i < 3000; ++i) {
      const bool stopped = i > 1000 && i < 1300;
      s += stopped ? 0.0 : 0.2;
      odometry.push_back({i * 0.02, {30.0 * std::cos(s / 30.0), 30.0 * std::sin(s / 30.0)}});
    }
    reference::Playhead expected;
    replay::Playhead actual;
    double t = 0.0;
    for (int step = 0; step < 2500; ++step) {
      t += 0.033;
      const std::size_t on_track = std::min<std::size_t>(2999, static_cast<std::size_t>(step * 1.2));
      const auto & here = odometry[on_track].second;
      const double x = here.x + noise(random), y = here.y + noise(random);
      const double speed = (step % 400 < 150) ? 0.1 : 3.0;  // stops now and then
      const auto expected_index = expected.update(odometry, x, y, speed, t);
      const auto actual_index = actual.advance(
        odometry.size(), [&](std::size_t i) { return odometry[i].first; },
        [&](std::size_t i) -> const Point & { return odometry[i].second; }, x, y, speed, t);
      ASSERT_EQ(actual_index, expected_index) << "round " << round << " step " << step;
      ASSERT_EQ(actual.dwelling(), expected.dwell_anchor_.has_value());
      if (actual.dwelling()) {
        ASSERT_EQ(actual.dwellBagTime(), expected.dwell_anchor_->bag_time);
      }
    }
  }
}

TEST(ReplayPlayback, PlayheadStartsAtTheNearestSampleAndNeverGoesBack)
{
  std::vector<Point> p;
  for (int i = 0; i < 100; ++i) p.push_back({static_cast<double>(i), 0.0});
  const auto time_at = [](std::size_t i) { return i * 0.02; };
  const auto position_at = [&](std::size_t i) -> const Point & { return p[i]; };

  replay::Playhead playhead;
  EXPECT_FALSE(playhead.index());
  EXPECT_EQ(playhead.advance(p.size(), time_at, position_at, 40.2, 0.0, 3.0, 0.0), 40u);
  EXPECT_EQ(playhead.advance(p.size(), time_at, position_at, 55.0, 0.0, 3.0, 0.1), 55u);
  EXPECT_EQ(playhead.advance(p.size(), time_at, position_at, 20.0, 0.0, 3.0, 0.2), 55u);  // not back

  playhead.reset();
  EXPECT_FALSE(playhead.index());
  EXPECT_FALSE(playhead.dwelling());
}

TEST(ReplayPlayback, PlayheadAdvancesAtTheRecordedPaceWhileTheEgoIsStopped)
{
  std::vector<Point> p;
  for (int i = 0; i < 100; ++i) p.push_back({static_cast<double>(i), 0.0});
  const auto time_at = [](std::size_t i) { return i * 0.02; };
  const auto position_at = [&](std::size_t i) -> const Point & { return p[i]; };

  replay::Playhead playhead;
  playhead.advance(p.size(), time_at, position_at, 10.0, 0.0, 3.0, 0.0);  // at 10
  EXPECT_FALSE(playhead.dwelling());
  playhead.advance(p.size(), time_at, position_at, 10.0, 0.0, 0.0, 1.0);  // stops: anchor at t = 1
  EXPECT_TRUE(playhead.dwelling());
  EXPECT_DOUBLE_EQ(playhead.dwellBagTime(), 0.2);
  EXPECT_EQ(playhead.advance(p.size(), time_at, position_at, 10.0, 0.0, 0.0, 1.1), 15u);  // 0.1 s on
  playhead.advance(p.size(), time_at, position_at, 15.0, 0.0, 3.0, 1.2);  // moves again
  EXPECT_FALSE(playhead.dwelling());
}
}  // namespace
