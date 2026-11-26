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

#include "null_objects.hpp"

#include <rosbag2_storage/metadata_io.hpp>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace lockstep_runner
{
namespace
{
class NullRecordedObjects : public RecordedObjects
{
public:
  explicit NullRecordedObjects(Nanoseconds epoch) : epoch_(epoch) {}

  Nanoseconds epoch() const override { return epoch_; }

  std::optional<autoware_perception_msgs::msg::TrackedObjects> at(
    Nanoseconds, const EgoState &) override
  {
    return std::nullopt;
  }

private:
  Nanoseconds epoch_;
};
}  // namespace

std::unique_ptr<RecordedObjects> make_null_replayer(const ReplayConfig & config)
{
  const std::filesystem::path bag(config.bag_path);
  const auto folder = std::filesystem::is_directory(bag) ? bag : bag.parent_path();
  rosbag2_storage::MetadataIo io;
  if (!io.metadata_file_exists(folder.string())) {
    throw std::runtime_error("no metadata.yaml in " + folder.string() + " to take the bag's start from");
  }
  const auto metadata = io.read_metadata(folder.string());
  const Nanoseconds start = metadata.starting_time.time_since_epoch().count();
  return std::make_unique<NullRecordedObjects>(
    start + static_cast<Nanoseconds>(std::llround(config.replay_start_time * 1e9)));
}
}  // namespace lockstep_runner
