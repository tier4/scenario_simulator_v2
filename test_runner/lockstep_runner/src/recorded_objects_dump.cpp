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

// Steps the replayer over a window and prints, per step, what at() returns, for comparison with an
// independent reader (and with itself, for determinism). Timings go to stderr so stdout is stable.
//
//   lockstep_runner_replay_dump --bag <mcap or folder> --start <replay_start_time, s>
//     --end <last scenario time, s> [--step <s, default 0.1>] [--topic <name>]
//
// stdout: "epoch <ns>", then one line per step:
//   t=<scenario ns> n=<objects> stamp=<sec>.<nanosec> frame=<frame_id> ids=<uuid hex>,...
// ("stamp=- frame=-" before the first message).

#include <lockstep_runner/seams.hpp>

#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace
{
double seconds_since(std::chrono::steady_clock::time_point start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}
}  // namespace

int main(int argc, char ** argv)
{
  lockstep_runner::ReplayConfig config;
  double end = -1.0;
  double step = 0.1;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const std::string value = argv[i + 1];
    if (key == "--bag") {
      config.bag_path = value;
    } else if (key == "--start") {
      config.replay_start_time = std::stod(value);
    } else if (key == "--end") {
      end = std::stod(value);
    } else if (key == "--step") {
      step = std::stod(value);
    } else if (key == "--topic") {
      config.topic = value;
    } else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      return 2;
    }
  }
  if (config.bag_path.empty() || end < 0.0 || step <= 0.0) {
    std::fprintf(stderr, "usage: %s --bag <path> --start <s> --end <s> [--step <s>]\n", argv[0]);
    return 2;
  }

  const auto t0 = std::chrono::steady_clock::now();
  const auto replayer = lockstep_runner::make_replayer(config);
  const double init_s = seconds_since(t0);
  std::printf("epoch %" PRId64 "\n", replayer->epoch());

  const auto step_ns = static_cast<lockstep_runner::Nanoseconds>(std::llround(step * 1e9));
  const auto end_ns = static_cast<lockstep_runner::Nanoseconds>(std::llround(end * 1e9));
  const auto t1 = std::chrono::steady_clock::now();
  std::size_t steps = 0;
  for (lockstep_runner::Nanoseconds t = 0; t <= end_ns; t += step_ns, ++steps) {
    const auto message = replayer->at(t, lockstep_runner::EgoState{});
    if (!message) {
      std::printf("t=%" PRId64 " n=0 stamp=- frame=- ids=\n", t);
      continue;
    }
    std::printf(
      "t=%" PRId64 " n=%zu stamp=%d.%09u frame=%s ids=", t, message->objects.size(),
      message->header.stamp.sec, message->header.stamp.nanosec, message->header.frame_id.c_str());
    for (std::size_t i = 0; i < message->objects.size(); ++i) {
      if (i) std::printf(",");
      for (const auto byte : message->objects[i].object_id.uuid) std::printf("%02x", byte);
    }
    std::printf("\n");
  }
  const double read_s = seconds_since(t1);
  std::fprintf(
    stderr, "init %.3f s (open + seek), %zu steps %.3f s (lazy read + copy)\n", init_s, steps,
    read_s);
  return 0;
}
