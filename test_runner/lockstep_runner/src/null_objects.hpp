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

#ifndef LOCKSTEP_RUNNER__NULL_OBJECTS_HPP_
#define LOCKSTEP_RUNNER__NULL_OBJECTS_HPP_

#include <lockstep_runner/seams.hpp>

#include <memory>

namespace lockstep_runner
{
// Stands in for the replayer while the runner is built without it: the recording's epoch (from
// the metadata.yaml next to the bag) and no objects at all.
std::unique_ptr<RecordedObjects> make_null_replayer(const ReplayConfig & config);
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__NULL_OBJECTS_HPP_
