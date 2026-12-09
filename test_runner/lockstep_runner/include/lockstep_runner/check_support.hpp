// Copyright 2026 TIER IV, Inc.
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

#ifndef LOCKSTEP_RUNNER__CHECK_SUPPORT_HPP_
#define LOCKSTEP_RUNNER__CHECK_SUPPORT_HPP_

#include <cstdio>
#include <exception>
#include <functional>
#include <stdexcept>
#include <string>

// The pass/fail reporting the standalone check executables (lockstep_control_check, lockstep_ego_check) share:
// `check` prints "[name] OK: <what body returned>" or "[name] FAIL: <what it threw>" and counts the failures.
namespace lockstep_runner::check_support
{
inline int failures = 0;

inline void check(const std::string & name, const std::function<std::string()> & body)
{
  try {
    std::printf("[%s] OK: %s\n", name.c_str(), body().c_str());
  } catch (const std::exception & error) {
    ++failures;
    std::printf("[%s] FAIL: %s\n", name.c_str(), error.what());
  }
  std::fflush(stdout);
}

inline void expect(bool condition, const std::string & what)
{
  if (!condition) throw std::runtime_error(what);
}
}  // namespace lockstep_runner::check_support

#endif  // LOCKSTEP_RUNNER__CHECK_SUPPORT_HPP_
