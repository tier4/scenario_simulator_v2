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

// Steps the recorded ego over a window and prints its state per step (%.17g), for comparison with an
// independent reader and with itself. Timings go to stderr.
//
//   lockstep_runner_recorded_ego_dump --bag <mcap or folder> --start <replay_start_time, s>
//     --end <last scenario time, s> [--step <s, default 0.1>]
//
// stdout: "steering <0|1>", then per step:
//   t=<ns> x y z yaw vx vy wz ax steer

#include <lockstep_runner/seams.hpp>

#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <string>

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
    } else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      return 2;
    }
  }
  if (config.bag_path.empty() || end < 0.0 || step <= 0.0) {
    std::fprintf(stderr, "usage: %s --bag <path> --start <s> --end <s> [--step <s>]\n", argv[0]);
    return 2;
  }

  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  const auto ego = lockstep_runner::make_recorded_ego(config);
  const double init_s = std::chrono::duration<double>(clock::now() - t0).count();
  std::printf("steering %d\n", ego->has_steering() ? 1 : 0);

  const auto step_ns = static_cast<lockstep_runner::Nanoseconds>(std::llround(step * 1e9));
  const auto end_ns = static_cast<lockstep_runner::Nanoseconds>(std::llround(end * 1e9));
  const auto t1 = clock::now();
  std::size_t steps = 0;
  for (lockstep_runner::Nanoseconds t = 0; t <= end_ns; t += step_ns, ++steps) {
    const auto s = ego->at(t);
    if (!s) {
      std::printf("t=%" PRId64 " -\n", t);
      continue;
    }
    std::printf(
      "t=%" PRId64 " %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", t, s->x, s->y, s->z,
      s->yaw, s->longitudinal_velocity, s->lateral_velocity, s->yaw_rate,
      s->longitudinal_acceleration, s->steering_angle);
  }
  const double read_s = std::chrono::duration<double>(clock::now() - t1).count();
  std::fprintf(stderr, "init %.3f s (open + seek + read to t=0), %zu steps %.3f s\n", init_s, steps, read_s);
  return 0;
}
