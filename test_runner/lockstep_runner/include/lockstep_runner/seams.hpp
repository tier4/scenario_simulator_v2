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

// The seams between the parts of the lockstep runner. The runner never reads ROS time, never spins
// an executor and never waits: one thread calls each part in a fixed order on an integer-nanosecond
// clock it owns. Parts are written against these declarations so they can be built separately.

#ifndef LOCKSTEP_RUNNER__SEAMS_HPP_
#define LOCKSTEP_RUNNER__SEAMS_HPP_

#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lockstep_runner
{
using Nanoseconds = std::int64_t;

// --- Time ---------------------------------------------------------------------------------------
//
// scenario_t: nanoseconds since the scenario's time 0 (the interpreter's simulation time).
// epoch:      the bag time that corresponds to scenario time 0, i.e. the recording's starting time
//             plus replay_start_time (section.json). This is the axis of the psim time in [r-070].
// ROS time:   every Node that needs a clock gets epoch + scenario_t through rcl_set_ros_time_override,
//             and the written mcap uses the same axis. A message from the bag reaches a component
//             with header.stamp = ros_time(scenario_t of the tick it is handed over), as psim's
//             reproducer stamps it with its publish time.
struct Timeline
{
  Nanoseconds epoch{0};
  Nanoseconds ros_time(Nanoseconds scenario_t) const { return epoch + scenario_t; }
};

// A part runs on the ticks where (scenario_t - offset) is a multiple of its period. Periods are
// integer nanoseconds; the base tick is their greatest common divisor (as in mlp_tool).
struct Schedule
{
  Nanoseconds period{0};
  Nanoseconds offset{0};
  bool due(Nanoseconds scenario_t) const
  {
    return scenario_t >= offset && (scenario_t - offset) % period == 0;
  }
};

// --- Ego ----------------------------------------------------------------------------------------
//
// The kinematic state of the ego in the map frame. Read from the headless ego after each step and
// written into it to start (the xosc's initial speed) or to follow the bag during the preroll.
struct EgoState
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
  double longitudinal_velocity{0.0};
  double lateral_velocity{0.0};
  double yaw_rate{0.0};
  double longitudinal_acceleration{0.0};
  double steering_angle{0.0};
};

// The command the delay vehicle model integrates (after vehicle_cmd_gate's filter).
struct ControlCommand
{
  double acceleration{0.0};
  double steering_angle{0.0};
};

// --- Recorded objects ---------------------------------------------------------------------------
//
// What the replayer reads from the bag: the topic and the time mapping of section.json.
struct ReplayConfig
{
  std::string bag_path;  // a file or a rosbag2 folder
  std::string topic{"/perception/object_recognition/tracking/objects"};
  double replay_start_time{0.0};    // seconds; bag time of scenario time 0 = start + this
  double replay_ego_duration{0.0};  // seconds; preroll length during which the ego follows the bag
};

// Recorded objects, played back by scenario time (the replayer) or, later, by the ego's position
// (the reproducer). Deterministic: the same calls give the same messages, and nothing runs in the
// background.
class RecordedObjects
{
public:
  virtual ~RecordedObjects() = default;
  // The epoch of the timeline the recording implies (see Timeline).
  virtual Nanoseconds epoch() const = 0;
  // The latest message whose scenario time is at or before scenario_t, or nullopt before the first
  // one. Header stamps are left as the bag has them; the runner restamps a message with the tick
  // it hands it over (see Timeline).
  virtual std::optional<autoware_perception_msgs::msg::TrackedObjects> at(
    Nanoseconds scenario_t, const EgoState & ego) = 0;
};

std::unique_ptr<RecordedObjects> make_replayer(const ReplayConfig & config);

// The recorded ego, for the preroll (scenario time 0 to replay_ego_duration, during which the runner
// writes it into the headless ego). Follows SSv2's EgoBagReplayer and EgoEntitySimulation's replayed
// steering: the same time axis as RecordedObjects (log time; samples before scenario time 0 are kept),
// /localization/kinematic_state (pose, twist), /localization/acceleration (accel.linear.x) and
// /vehicle/status/steering_status (steering_tire_angle) each interpolated linearly between the
// samples around scenario_t (orientation by tf2 slerp, yaw from it), clamped to the first and last
// sample. Note that SSv2 looks the steering up at the scenario time after the step (t + step), the
// rest at t. Deterministic, nothing in the background.
class RecordedEgo
{
public:
  virtual ~RecordedEgo() = default;
  // nullopt only when the bag holds no odometry sample (make_recorded_ego throws on a missing topic).
  virtual std::optional<EgoState> at(Nanoseconds scenario_t) = 0;
  // false when the bag has no steering topic: steering_angle is 0 then, and SSv2 derives the steer
  // from the yaw rate (syncYawSteer) instead.
  virtual bool has_steering() const = 0;
};

std::unique_ptr<RecordedEgo> make_recorded_ego(const ReplayConfig & config);

// Recorded traffic signals (/perception/traffic_light_recognition/traffic_signals), the input psim's
// planner, modifier and selector read: in psim it is SSS's PerceptionReproducer replaying the bag
// (the scenarios have no TrafficSignalController). Same time axis as RecordedObjects, but played back
// as SSS's TrafficLightBagStream::publishUpTo does, because the planner keeps every message (the
// signals come at ~24 Hz, faster than the 30 Hz frame) and their stamps matter (the recorded stamps
// lag the log time by ~0.1 s, against the planner's 0.2 s timeout):
//   take_up_to(t) returns the messages with scenario time at or before t that no earlier call
//   returned, oldest first, each with stamp = epoch + t (the ROS time of the frame that publishes it)
//   and its predictions' predicted_stamp shifted by the same amount. A t below an earlier one returns
//   nothing. Consumers that poll the latest message (modifier, selector) get the last one returned.
// Unlike RecordedObjects (whose messages keep the recorded stamps and are restamped by the loop),
// the signals are restamped here, by the replayer.
// Deterministic, nothing in the background.
class RecordedTrafficSignals
{
public:
  virtual ~RecordedTrafficSignals() = default;
  virtual Nanoseconds epoch() const = 0;
  virtual std::vector<autoware_perception_msgs::msg::TrafficLightGroupArray> take_up_to(
    Nanoseconds scenario_t) = 0;
};

// config.topic is not used (the signals' topic is fixed). A bag without the topic gives no messages,
// as in psim.
std::unique_ptr<RecordedTrafficSignals> make_recorded_traffic_signals(const ReplayConfig & config);

// Recorded objects (and signals) played back by the ego's position: SSS's PerceptionReproducerSensor
// with replay_use_position_based (SSv2 31b054ea3, updatePositionBased). Per frame, a playhead (an
// index into the recorded /localization/kinematic_state from scenario time 0 on) is moved:
//   - first frame: the recorded sample nearest the ego (2D, over every sample);
//   - ego speed (hypot of longitudinal and lateral velocity) > 0.5 m/s: the nearest sample in
//     [playhead - 50, playhead + 600), never moving back;
//   - otherwise: from the frame the ego stopped, in recorded time at the scenario's pace.
// The objects and the signals are the recorded messages nearest in time to the playhead's sample,
// handed over on every frame (as the sensor publishes them every frame), so the runner hands the
// objects to the planner on every frame too instead of only when the bag's stamp changes.
// Times are the sensor's double seconds ((log time - starting time) - replay_start_time), so ties
// resolve as in psim. Before scenario time 0 (t < 0), at() gives the objects nearest time 0 without
// moving the playhead (the sensor's seeding). Deterministic, nothing in the background.
class Reproducer : public RecordedObjects
{
public:
  // Moves the playhead for frame scenario_t with the ego's state after that frame's step (psim's SSS
  // sees the ego it just stepped to scenario_t), and returns the objects there, header stamp as
  // recorded (the runner restamps). A second call with the same scenario_t does not move it again.
  // nullopt only when the bag has no objects. Throws if scenario_t goes back.
  std::optional<autoware_perception_msgs::msg::TrackedObjects> at(
    Nanoseconds scenario_t, const EgoState & ego) override = 0;
  // The signals for the frame of the last at(): the recorded message nearest the playhead's time,
  // stamp = epoch + scenario_t and predictions shifted by as much (as RecordedTrafficSignals), or
  // nullopt when the bag has none. The planner keeps every message it gets: hand it this one every
  // frame, as the sensor publishes it every frame.
  virtual std::optional<autoware_perception_msgs::msg::TrafficLightGroupArray> traffic_signals() const = 0;
  // The playhead's recorded time (scenario time of the odometry sample), for logs and checks.
  virtual double playhead_time() const = 0;
  virtual std::size_t playhead_index() const = 0;
};

// Throws if the bag has no /localization/kinematic_state after scenario time 0 (the sensor would
// publish nothing). config.topic is the objects' topic.
std::unique_ptr<Reproducer> make_reproducer(const ReplayConfig & config);

}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__SEAMS_HPP_
