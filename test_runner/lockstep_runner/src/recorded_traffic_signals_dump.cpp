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

// Calls take_up_to on the runner's frame grid (k * frame period, k = 0.. up to --end) and prints every
// message handed over, for comparison with an independent reader and with itself. Then checks the
// call-sequence rules on a second replayer (a skip, a repeated t, a t going back); the result goes to
// stderr with the timings, and the exit code is 1 when a rule fails.
//
//   lockstep_runner_recorded_traffic_signals_dump --bag <mcap or folder> --start <s> --end <s>
//     [--frame-period-ns <ns, default 33333333>]
//
// stdout: "epoch <ns>", then per message:
//   t=<frame ns> stamp=<sec>.<nanosec> groups=<id>:<color>/<shape>/<status>/<confidence %.9g>,...;...
//     preds=<number of predictions>

#include <lockstep_runner/seams.hpp>

#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace
{
using lockstep_runner::Nanoseconds;
using Message = autoware_perception_msgs::msg::TrafficLightGroupArray;

std::string groups(const Message & m)
{
  std::string s;
  char buffer[128];
  for (const auto & g : m.traffic_light_groups) {
    if (!s.empty()) s += ';';
    s += std::to_string(g.traffic_light_group_id) + ':';
    for (std::size_t i = 0; i < g.elements.size(); ++i) {
      const auto & e = g.elements[i];
      std::snprintf(
        buffer, sizeof(buffer), "%s%u/%u/%u/%.9g", i ? "," : "", e.color, e.shape, e.status,
        e.confidence);
      s += buffer;
    }
  }
  return s;
}

std::size_t predictions(const Message & m)
{
  std::size_t n = 0;
  for (const auto & g : m.traffic_light_groups) n += g.predictions.size();
  return n;
}
}  // namespace

int main(int argc, char ** argv)
{
  lockstep_runner::ReplayConfig config;
  double end = -1.0;
  Nanoseconds frame = 33'333'333;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const std::string value = argv[i + 1];
    if (key == "--bag") {
      config.bag_path = value;
    } else if (key == "--start") {
      config.replay_start_time = std::stod(value);
    } else if (key == "--end") {
      end = std::stod(value);
    } else if (key == "--frame-period-ns") {
      frame = std::stoll(value);
    } else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      return 2;
    }
  }
  if (config.bag_path.empty() || end < 0.0 || frame <= 0) {
    std::fprintf(stderr, "usage: %s --bag <path> --start <s> --end <s>\n", argv[0]);
    return 2;
  }
  const auto end_ns = static_cast<Nanoseconds>(std::llround(end * 1e9));

  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  auto signals = lockstep_runner::make_recorded_traffic_signals(config);
  const double init_s = std::chrono::duration<double>(clock::now() - t0).count();
  std::printf("epoch %" PRId64 "\n", signals->epoch());

  const auto t1 = clock::now();
  std::vector<std::string> fine;  // the messages without stamps, for the sequence check
  std::size_t frames = 0;
  for (Nanoseconds t = 0; t <= end_ns; t += frame, ++frames) {
    for (const auto & m : signals->take_up_to(t)) {
      std::printf(
        "t=%" PRId64 " stamp=%d.%09u groups=%s preds=%zu\n", t, m.stamp.sec, m.stamp.nanosec,
        groups(m).c_str(), predictions(m));
      fine.push_back(groups(m));
    }
  }
  const double read_s = std::chrono::duration<double>(clock::now() - t1).count();

  // Call-sequence rules: up to the middle in one call, then the same t again, then back, then to the
  // last frame: the concatenation equals the fine grid's, the repeated and the earlier t give nothing,
  // and every stamp is epoch + the t of its call.
  const Nanoseconds last = (end_ns / frame) * frame;
  const Nanoseconds middle = (last / frame / 2) * frame;
  auto again = lockstep_runner::make_recorded_traffic_signals(config);
  std::vector<std::string> coarse;
  bool ok = true;
  for (const Nanoseconds t : {middle, middle, middle / 2, last}) {
    const auto due = again->take_up_to(t);
    if ((t == middle && !coarse.empty() && !due.empty()) || (t < middle && !due.empty())) ok = false;
    for (const auto & m : due) {
      ok = ok && m.stamp.sec * 1'000'000'000LL + m.stamp.nanosec == again->epoch() + t;
      coarse.push_back(groups(m));
    }
  }
  ok = ok && coarse == fine;
  std::fprintf(
    stderr, "init %.3f s (open + seek), %zu frames %.3f s, %zu messages; sequence check %s\n",
    init_s, frames, read_s, fine.size(), ok ? "OK" : "FAILED");
  return ok ? 0 : 1;
}
