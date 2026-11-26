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

// map_based_prediction as a function: TrackedObjects in, PredictedObjects out, on the caller's thread
// and clock. Assembled from the classes autoware_map_based_prediction installs (MapCallback,
// NodeState, PredictorVehicle, PredictorVru, PathGenerator, TrafficSignalStopPredictor, utils), with
// no change to universe and nothing that goes through DDS:
//   - the parameters are declared on the caller's node exactly as MapBasedPredictionNode's
//     constructor declares them (same names, no defaults: a missing one throws), so a node made with
//     the launch's param file gets the launch's values;
//   - the map goes through MapCallback::mapCallback, as the node's /vector_map subscription does;
//   - predict() is ObjectsCallback::objectsCallback with its two DDS edges replaced by arguments:
//     the traffic signals the node polls (InterProcessPollingSubscriber, Latest) are passed in, and
//     the output the node publishes is returned. ObjectsCallback itself is not used: it only
//     publishes, polls the signals with a DDS take(), and starts a TransformListener.
// Not reproduced: the TF lookup for objects outside the map frame (throws instead), the
// diagnostics (processing time), the processing-time publishers and the TimeKeeper.

#ifndef LOCKSTEP_RUNNER__PREDICTION_HPP_
#define LOCKSTEP_RUNNER__PREDICTION_HPP_

#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cstdint>
#include <memory>

namespace lockstep_runner
{
class Prediction
{
public:
  // node: never spun; holds the parameters (made with the launch's map_based_prediction.param.yaml)
  // and the clock the predictors read (now() in the vehicle and crosswalk-user predictors), which
  // predict() sets to its ros_time through rcl_set_ros_time_override. The node must outlive this.
  // map: the LaneletMapBin the node would receive on /map/vector_map.
  Prediction(rclcpp::Node & node, const autoware_map_msgs::msg::LaneletMapBin & map);
  ~Prediction();
  Prediction(const Prediction &) = delete;
  Prediction & operator=(const Prediction &) = delete;

  // One call of the node's objects callback, at ROS time ros_time_ns (the node's now()).
  // traffic_signals: the latest message on the node's /traffic_signals input as of this call, or
  // nullptr if none has come yet. As the node's Latest polling does, the same message is handed in
  // again on every call until a newer one arrives (the predictors are fed it every call).
  // objects must be in the map frame (std::invalid_argument otherwise).
  autoware_perception_msgs::msg::PredictedObjects predict(
    const autoware_perception_msgs::msg::TrackedObjects & objects,
    const autoware_perception_msgs::msg::TrafficLightGroupArray * traffic_signals,
    std::int64_t ros_time_ns);

  // The markers the node would publish on ~/maneuver for the last predict(), when
  // publish_debug_markers is true (as in autoware_launch). Built only then, as in the node.
  const visualization_msgs::msg::MarkerArray & debug_markers() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__PREDICTION_HPP_
