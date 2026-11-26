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

// Drives make_reproducer with an ego trace and prints what it selects, one line per frame, for
// comparison with test/reproducer_reference.py:
//   t=<ns> ph=<playhead index> pt=<playhead time %.17g> obj=<stamp sec.nsec>/<n> sig=<n groups>:<id:color,...>
// The trace has one frame per line: <scenario_t ns> <x> <y> <longitudinal velocity> <lateral velocity>.
//
//   lockstep_runner_reproducer_dump --bag <bag> --start <s> --trace <file>

#include <lockstep_runner/seams.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

int main(int argc, char ** argv)
{
  try {
    lockstep_runner::ReplayConfig config;
    std::string trace;
    for (int i = 1; i + 1 < argc; i += 2) {
      const std::string arg = argv[i], value = argv[i + 1];
      if (arg == "--bag") config.bag_path = value;
      else if (arg == "--start") config.replay_start_time = std::stod(value);
      else if (arg == "--trace") trace = value;
      else throw std::runtime_error("unknown option " + arg);
    }
    if (config.bag_path.empty() || trace.empty()) throw std::runtime_error("--bag and --trace are required");
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();
    auto reproducer = lockstep_runner::make_reproducer(config);
    const auto t1 = Clock::now();
    std::printf("epoch=%lld\n", static_cast<long long>(reproducer->epoch()));
    std::ifstream in(trace);
    std::string line;
    size_t frames = 0;
    while (std::getline(in, line)) {
      std::istringstream fields(line);
      long long t = 0;
      lockstep_runner::EgoState ego;
      if (!(fields >> t >> ego.x >> ego.y >> ego.longitudinal_velocity >> ego.lateral_velocity)) continue;
      const auto objects = reproducer->at(t, ego);
      const auto signals = reproducer->traffic_signals();
      std::printf("t=%lld ph=%zu pt=%.17g obj=", t, reproducer->playhead_index(), reproducer->playhead_time());
      if (objects) {
        std::printf("%d.%09u/%zu", objects->header.stamp.sec, objects->header.stamp.nanosec, objects->objects.size());
      } else {
        std::printf("none");
      }
      std::printf(" sig=");
      if (signals) {
        std::printf("%zu:", signals->traffic_light_groups.size());
        for (const auto & g : signals->traffic_light_groups) {
          std::printf("%lld:%d,", static_cast<long long>(g.traffic_light_group_id),
                      g.elements.empty() ? -1 : static_cast<int>(g.elements.front().color));
        }
      } else {
        std::printf("none");
      }
      std::printf("\n");
      ++frames;
    }
    const auto t2 = Clock::now();
    std::cerr << "make_reproducer " << std::chrono::duration<double>(t1 - t0).count() << " s, " << frames
              << " frames " << std::chrono::duration<double>(t2 - t1).count() << " s" << std::endl;
  } catch (const std::exception & error) {
    std::cerr << "error: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
