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

// The parameter block and the body of predict() are copies of autoware_map_based_prediction
// (universe dce04b89): src/map_based_prediction_node.cpp (MapBasedPredictionNode's constructor) and
// lib/map_based_prediction_node/callbacks.cpp (ObjectsCallback::objectsCallback). Keep them in step
// with it; lockstep_runner_prediction_check compares this against the node (parameters and output).
//
// The same file builds against an underlay whose map_based_prediction differs (CMakeLists.txt reads
// which, as the LR_MBP_* definitions): one without the priority predictor, the path cut and the label
// remap declares and calls what its own node does (universe e2b59f1 is one: its predictors take
// agnocast_wrapper::Node, it has behavior_model.object_deceleration.* and
// lane_change_path_suppression.* instead, and its crosswalk predictor takes no debug markers).

#include "lockstep_runner/prediction.hpp"
#include "lockstep_runner/ros_compat.hpp"
#ifdef LR_MBP_PRIORITY
#include "lockstep_runner/signal_stop_predictor.hpp"
#endif

#include <autoware/map_based_prediction/map_based_prediction_node/callbacks.hpp>
#include <autoware/map_based_prediction/params.hpp>
#ifdef LR_MBP_PATH_CUT
#include <autoware/map_based_prediction/path_cut/path_cut_utils.hpp>
#endif
#include <autoware/map_based_prediction/utils.hpp>
#include <autoware/object_recognition_utils/object_recognition_utils.hpp>
#include <rcl/time.h>
#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#if defined(LR_MBP_PRIORITY) && !defined(LR_MBP_PATH_CUT)
#error "the runner's priority predictor copy needs the path cut (signal_stop_predictor.hpp includes it)"
#endif

namespace lockstep_runner
{
namespace mbp = autoware::map_based_prediction;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::PredictedPath;
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;

#ifdef LR_MBP_OBJECT_DECEL
namespace
{
// Every class defined in ObjectClassification, as the node names them.
const std::vector<std::pair<ObjectClassification::_label_type, std::string>> object_label_names = {
  {ObjectClassification::UNKNOWN, "unknown"},
  {ObjectClassification::CAR, "car"},
  {ObjectClassification::TRUCK, "truck"},
  {ObjectClassification::BUS, "bus"},
  {ObjectClassification::TRAILER, "trailer"},
  {ObjectClassification::MOTORCYCLE, "motorcycle"},
  {ObjectClassification::BICYCLE, "bicycle"},
  {ObjectClassification::PEDESTRIAN, "pedestrian"},
  {ObjectClassification::ANIMAL, "animal"},
  {ObjectClassification::HAZARD, "hazard"},
  {ObjectClassification::OVER_DRIVABLE, "over_drivable"},
  {ObjectClassification::UNDER_DRIVABLE, "under_drivable"}};

// autoware_utils::get_or_declare_parameter
template <typename T>
T get_or_declare(rclcpp::Node & node, const std::string & name)
{
  return node.has_parameter(name) ? node.get_parameter(name).get_value<T>()
                                  : node.declare_parameter<T>(name);
}

// declare_object_deceleration_params of the node: the deceleration of every class, defaulting to the
// base value for the classes the parameter file does not list.
mbp::utils::ObjectDecelerationParams declare_object_deceleration_params(
  rclcpp::Node & node, const std::string & ns)
{
  const double base = get_or_declare<double>(node, ns + "base");
  mbp::utils::ObjectDecelerationParams params;
  for (const auto & [label, object_label] : object_label_names) {
    params.per_label.emplace(label, node.declare_parameter<double>(ns + object_label, base));
  }
  return params;
}
}  // namespace
#endif

#ifdef LR_MBP_LC_SUPPRESSION
namespace
{
// declare_lane_change_path_suppression_params of the node, on the node that holds the parameters.
void declare_lane_change_path_suppression_params(rclcpp::Node & node, mbp::PathProcessor::Params & params)
{
  params.lane_change_path_suppression_enable =
    node.declare_parameter<bool>("lane_change_path_suppression.enable");
  params.lane_change_path_suppression_keep_when_lane_ends =
    node.declare_parameter<bool>("lane_change_path_suppression.keep_when_lane_ends");
  rcl_interfaces::msg::ParameterDescriptor rescue_descriptor;
  rcl_interfaces::msg::FloatingPointRange rescue_range;
  rescue_range.from_value = 0.0;
  rescue_range.to_value = std::numeric_limits<double>::max();
  rescue_descriptor.floating_point_range.push_back(rescue_range);
  params.lane_change_path_suppression_lane_end_rescue_time_horizon = node.declare_parameter<double>(
    "lane_change_path_suppression.lane_end_rescue_time_horizon", 5.0, rescue_descriptor);
  if (
    !std::isfinite(params.lane_change_path_suppression_lane_end_rescue_time_horizon) ||
    params.lane_change_path_suppression_lane_end_rescue_time_horizon < 0.0) {
    throw std::invalid_argument("lane_end_rescue_time_horizon must be finite and nonnegative");
  }
}
}  // namespace
#endif

struct Prediction::Impl
{
  rclcpp::Node & node;
  mbp::NodeState state;
  bool use_debug_markers{false};
  visualization_msgs::msg::MarkerArray debug_markers;
#ifdef LR_MBP_PRIORITY
  std::optional<SignalStopPredictor> stop_predictor;  // in place of state.priority_predictor
#endif

  explicit Impl(rclcpp::Node & n) : node(n) {}

  void set_time(std::int64_t ros_time_ns)
  {
    if (rcl_set_ros_time_override(node.get_clock()->get_clock_handle(), ros_time_ns) != RCL_RET_OK) {
      throw std::runtime_error(std::string("failed to set the clock of ") + node.get_name());
    }
  }

  // MapBasedPredictionNode::MapBasedPredictionNode, without the subscriptions, the publishers, the
  // diagnostics and the dynamic reconfigure. The parameters it reads only for those are declared
  // too, so that the node's declared set is the same.
  void declare_parameters()
  {
    using mbp::PredictorVehicle;
    using mbp::PredictorVru;
    using mbp::PathGenerator;
    auto & n = node;

    // --- Prediction time horizons ---
    mbp::PredictionTimeHorizonParams time_horizon;
    time_horizon.vehicle = n.declare_parameter<double>("prediction_time_horizon.vehicle");
    time_horizon.pedestrian = n.declare_parameter<double>("prediction_time_horizon.pedestrian");
    time_horizon.unknown = n.declare_parameter<double>("prediction_time_horizon.unknown");

    const double prediction_sampling_dt = n.declare_parameter<double>("prediction_sampling_delta_time");

    // --- Vehicle predictor ---
    PredictorVehicle::Params vehicle_params;
    {
      auto & ot = vehicle_params.object_tracker;
      ot.dist_threshold_for_searching_lanelet =
        n.declare_parameter<double>("dist_threshold_for_searching_lanelet");
      ot.delta_yaw_threshold_for_searching_lanelet =
        n.declare_parameter<double>("delta_yaw_threshold_for_searching_lanelet");
      ot.sigma_lateral_offset = n.declare_parameter<double>("sigma_lateral_offset");
      ot.sigma_yaw_angle_deg = n.declare_parameter<double>("sigma_yaw_angle_deg");
      ot.cutoff_freq_of_velocity_lpf = n.declare_parameter<double>(
        "lane_change_detection.time_to_change_lane.cutoff_freq_of_velocity_for_lane_change_"
        "detection");
    }
    {
      auto & mp = vehicle_params.maneuver_predictor;
      mp.history_time_length = n.declare_parameter<double>("history_time_length");
      mp.lane_change_detection_method =
        n.declare_parameter<std::string>("lane_change_detection.method");
      mp.dist_threshold_to_bound = n.declare_parameter<double>(
        "lane_change_detection.time_to_change_lane.dist_threshold_for_lane_change_detection");
      mp.time_threshold_to_bound = n.declare_parameter<double>(
        "lane_change_detection.time_to_change_lane.time_threshold_for_lane_change_detection");
      mp.dist_ratio_threshold_to_left_bound = n.declare_parameter<double>(
        "lane_change_detection.lat_diff_distance.dist_ratio_threshold_to_left_bound");
      mp.dist_ratio_threshold_to_right_bound = n.declare_parameter<double>(
        "lane_change_detection.lat_diff_distance.dist_ratio_threshold_to_right_bound");
      mp.diff_dist_threshold_to_left_bound = n.declare_parameter<double>(
        "lane_change_detection.lat_diff_distance.diff_dist_threshold_to_left_bound");
      mp.diff_dist_threshold_to_right_bound = n.declare_parameter<double>(
        "lane_change_detection.lat_diff_distance.diff_dist_threshold_to_right_bound");
      mp.num_continuous_state_transition =
        n.declare_parameter<int>("lane_change_detection.num_continuous_state_transition");
    }
    {
      auto & pp = vehicle_params.path_processor;
      pp.prediction_time_horizon = time_horizon.vehicle;
      pp.prediction_sampling_time_interval = prediction_sampling_dt;
      pp.lateral_control_time_horizon = n.declare_parameter<double>("lateral_control_time_horizon");
      pp.min_velocity_for_map_based_prediction =
        n.declare_parameter<double>("min_velocity_for_map_based_prediction");
      pp.reference_path_resolution = n.declare_parameter<double>("reference_path_resolution");
      pp.prediction_time_horizon_rate_for_validate_lane_length =
        n.declare_parameter<double>("prediction_time_horizon_rate_for_validate_shoulder_lane_length");
      pp.check_lateral_acceleration_constraints =
        n.declare_parameter<bool>("check_lateral_acceleration_constraints");
      pp.max_lateral_accel = n.declare_parameter<double>("max_lateral_accel");
      pp.min_acceleration_before_curve = n.declare_parameter<double>("min_acceleration_before_curve");
      pp.use_vehicle_acceleration = n.declare_parameter<bool>("use_vehicle_acceleration");
      pp.speed_limit_multiplier = n.declare_parameter<double>("speed_limit_multiplier");
      pp.acceleration_exponential_half_life =
        n.declare_parameter<double>("acceleration_exponential_half_life");
#ifdef LR_MBP_LC_SUPPRESSION
      declare_lane_change_path_suppression_params(n, pp);
#endif
      pp.consider_only_routable_neighbours =
        n.declare_parameter<bool>("lane_change_detection.consider_only_routable_neighbours");
    }
    state.predictor_vehicle = std::make_shared<PredictorVehicle>(compat::for_prediction(n));
    state.predictor_vehicle->setParams(vehicle_params);

#ifdef LR_MBP_PRIORITY
    // --- Priority prediction (traffic-signal stop hypotheses) ---
    state.params.use_priority_prediction = n.declare_parameter<bool>("priority_prediction.enable");
    mbp::priority_predictor::PriorityPredictionParams priority_params;
    priority_params.stop_time_hysteresis =
      n.declare_parameter<double>("priority_prediction.stop_time_hysteresis");
    priority_params.go_time_hysteresis =
      n.declare_parameter<double>("priority_prediction.go_time_hysteresis");
    priority_params.signal_retention_timeout =
      n.declare_parameter<double>("priority_prediction.signal_retention_timeout");
    const double signal_observation_timeout =
      n.declare_parameter<double>("priority_prediction.signal_observation_timeout");
    // The runner's copy of TrafficSignalStopPredictor (signal_stop_predictor.hpp: the same output,
    // a faster lanelet search). state.priority_predictor stays empty, so MapCallback does not build
    // the library's one; the map is given to this one after MapCallback.
    stop_predictor.emplace();
    stop_predictor->setParameters(priority_params, signal_observation_timeout);
#endif

#ifdef LR_MBP_PATH_CUT
    // --- Deceleration-aware path cut (per class max deceleration) ---
    mbp::path_cut::MaxDecelerationParams max_decel_params;
    max_decel_params.vehicle = n.declare_parameter<double>("path_cut.max_deceleration.vehicle");
    max_decel_params.pedestrian = n.declare_parameter<double>("path_cut.max_deceleration.pedestrian");
    max_decel_params.bicycle = n.declare_parameter<double>("path_cut.max_deceleration.bicycle");
    max_decel_params.motorcycle = n.declare_parameter<double>("path_cut.max_deceleration.motorcycle");
#ifdef LR_MBP_PRIORITY
    stop_predictor->set_max_deceleration(max_decel_params);
#endif
#endif

    // --- VRU predictor ---
    state.predictor_vru = std::make_shared<PredictorVru>(compat::for_prediction(n));
    {
      PredictorVru::Params vru_params;
      vru_params.prediction_time_horizon = time_horizon.pedestrian;
      vru_params.prediction_sampling_time_interval = prediction_sampling_dt;
      vru_params.min_crosswalk_user_velocity = n.declare_parameter<double>("min_crosswalk_user_velocity");
      vru_params.max_crosswalk_user_delta_yaw_threshold_for_lanelet =
        n.declare_parameter<double>("max_crosswalk_user_delta_yaw_threshold_for_lanelet");
      vru_params.max_crosswalk_user_on_road_distance =
        n.declare_parameter<double>("max_crosswalk_user_on_road_distance");
      vru_params.use_crosswalk_signal =
        n.declare_parameter<bool>("crosswalk_with_signal.use_crosswalk_signal");
#if defined(LR_MBP_PATH_CUT) && defined(LR_MBP_VRU_MAX_DECEL)
      vru_params.max_deceleration = max_decel_params;
#endif
#ifdef LR_MBP_OBJECT_DECEL
      vru_params.object_deceleration =
        declare_object_deceleration_params(n, "behavior_model.object_deceleration.");
#endif
      vru_params.traffic_signal.threshold_velocity_assumed_as_stopping =
        n.declare_parameter<double>("crosswalk_with_signal.threshold_velocity_assumed_as_stopping");
      vru_params.traffic_signal.distance_set_for_no_intention_to_walk =
        n.declare_parameter<std::vector<double>>(
          "crosswalk_with_signal.distance_set_for_no_intention_to_walk");
      vru_params.traffic_signal.timeout_set_for_no_intention_to_walk =
        n.declare_parameter<std::vector<double>>(
          "crosswalk_with_signal.timeout_set_for_no_intention_to_walk");
      vru_params.history.match_lost_and_appeared =
        n.declare_parameter<bool>("use_crosswalk_user_history.match_lost_and_appeared_users");
      vru_params.history.crossing_intention_duration =
        n.declare_parameter<double>("crossing_intention_duration");
      vru_params.history.no_crossing_intention_duration =
        n.declare_parameter<double>("no_crossing_intention_duration");
      state.predictor_vru->setParams(vru_params);
    }

    // --- Path generator for unknown-class objects ---
    state.path_generator = std::make_shared<PathGenerator>(prediction_sampling_dt);

    // --- Node params ---
    state.params.object_buffer_time_length = n.declare_parameter<double>("object_buffer_time_length");
    state.params.remember_lost_crosswalk_users =
      n.declare_parameter<bool>("use_crosswalk_user_history.remember_lost_users");
    state.params.prediction_time_horizon_unknown = time_horizon.unknown;
#ifdef LR_MBP_REMAP_LABELS
    state.params.remap_unsupported_labels_to_unknown =
      n.declare_parameter<bool>("remap_unsupported_labels_to_unknown");
#endif

    // --- Debug parameters: only the markers change what is computed (they are built, not
    // published); the processing-time publishers and the TimeKeeper are left out. ---
    n.declare_parameter<bool>("publish_processing_time");
    n.declare_parameter<bool>("publish_processing_time_detail");
    use_debug_markers = n.declare_parameter<bool>("publish_debug_markers");

    // --- Diagnostics params: declared, not used (no diagnostics) ---
    n.declare_parameter<double>("processing_time_tolerance");
    n.declare_parameter<double>("processing_time_consecutive_excess_tolerance");
  }

  // ObjectsCallback::objectsCallback, with the polled signals passed in and the output returned.
  PredictedObjects predict(
    const TrackedObjects & in_objects, const TrafficLightGroupArray * traffic_signals)
  {
    // ObjectsCallback::trafficSignalsCallback, called with the Latest-polled message.
    if (traffic_signals) {
      state.predictor_vru->setTrafficSignal(*traffic_signals);
#ifdef LR_MBP_PRIORITY
      if (stop_predictor) {
        stop_predictor->setTrafficSignal(*traffic_signals, rclcpp::Time(traffic_signals->stamp));
      }
#endif
    }

    if (in_objects.header.frame_id != "map") {
      // The node looks map <- frame_id up in TF (and drops the message if it cannot).
      throw std::invalid_argument(
        "lockstep_runner::Prediction takes objects in the map frame, not " + in_objects.header.frame_id);
    }

    const double objects_detected_time = rclcpp::Time(in_objects.header.stamp).seconds();

    state.predictor_vehicle->removeOldHistory(
      objects_detected_time, state.params.object_buffer_time_length);
    state.predictor_vru->removeOldKnownMatches(
      objects_detected_time, state.params.object_buffer_time_length);

    PredictedObjects output;
    output.header = in_objects.header;
    output.header.frame_id = "map";

    debug_markers = visualization_msgs::msg::MarkerArray{};
    [[maybe_unused]] auto * const markers = use_debug_markers ? &debug_markers : nullptr;

    state.predictor_vru->loadCurrentCrosswalkUsers(in_objects);

    for (const auto & object : in_objects.objects) {
      TrackedObject transformed_object = object;

      auto label_ =
        autoware::object_recognition_utils::getHighestProbLabel(transformed_object.classification);

#ifdef LR_MBP_REMAP_LABELS
      const bool is_known_label =
        label_ == ObjectClassification::CAR || label_ == ObjectClassification::BUS ||
        label_ == ObjectClassification::TRUCK || label_ == ObjectClassification::TRAILER ||
        label_ == ObjectClassification::PEDESTRIAN || label_ == ObjectClassification::BICYCLE ||
        label_ == ObjectClassification::MOTORCYCLE || label_ == ObjectClassification::UNKNOWN;
      if (state.params.remap_unsupported_labels_to_unknown && !is_known_label) {
        ObjectClassification unknown_classification;
        unknown_classification.label = ObjectClassification::UNKNOWN;
        unknown_classification.probability =
          autoware::object_recognition_utils::getHighestProbClassification(
            transformed_object.classification)
            .probability;
        transformed_object.classification = {unknown_classification};
        label_ = ObjectClassification::UNKNOWN;
      }
#endif

      const auto label = mbp::utils::changeVRULabelForPrediction(label_, object, state.lanelet_map_ptr);

      switch (label) {
        case ObjectClassification::PEDESTRIAN:
        case ObjectClassification::BICYCLE: {
#ifdef LR_MBP_VRU_MARKERS
          output.objects.emplace_back(
            state.predictor_vru->predict(output.header, transformed_object, markers));
#else
          output.objects.emplace_back(state.predictor_vru->predict(output.header, transformed_object));
#endif
          break;
        }
        case ObjectClassification::CAR:
        case ObjectClassification::BUS:
        case ObjectClassification::TRAILER:
        case ObjectClassification::MOTORCYCLE:
        case ObjectClassification::TRUCK: {
          auto predicted_object_opt = state.predictor_vehicle->predict(
            output.header, transformed_object, objects_detected_time, markers);

#ifdef LR_MBP_PRIORITY
          if (
            predicted_object_opt && state.params.use_priority_prediction &&
            stop_predictor) {
            predicted_object_opt->kinematics.predicted_paths =
              stop_predictor->addStopHypotheses(
                mbp::priority_predictor::ObjectPrediction{
                  transformed_object, predicted_object_opt->kinematics.predicted_paths},
                rclcpp::Time(output.header.stamp));
          }
#endif

          if (predicted_object_opt) output.objects.push_back(predicted_object_opt.value());
          break;
        }
        default: {
          auto predicted_unknown_object = mbp::utils::convertToPredictedObject(transformed_object);
          PredictedPath predicted_path = state.path_generator->generatePathForNonVehicleObject(
            transformed_object, state.params.prediction_time_horizon_unknown);
          predicted_path.confidence = 1.0;
          predicted_unknown_object.kinematics.predicted_paths.push_back(predicted_path);
          output.objects.push_back(predicted_unknown_object);
          break;
        }
      }
    }

    if (state.params.remember_lost_crosswalk_users) {
#ifdef LR_MBP_VRU_MARKERS
      PredictedObjects retrieved_objects = state.predictor_vru->retrieveUndetectedObjects(
        rclcpp::Time(in_objects.header.stamp), markers);
#else
      PredictedObjects retrieved_objects = state.predictor_vru->retrieveUndetectedObjects();
#endif
      output.objects.insert(
        output.objects.end(), retrieved_objects.objects.begin(), retrieved_objects.objects.end());
    }

    return output;
  }
};

Prediction::Prediction(rclcpp::Node & node, const autoware_map_msgs::msg::LaneletMapBin & map)
: impl_(std::make_unique<Impl>(node))
{
  if (rcl_enable_ros_time_override(node.get_clock()->get_clock_handle()) != RCL_RET_OK) {
    throw std::runtime_error(std::string("failed to override the clock of ") + node.get_name());
  }
  impl_->declare_parameters();
  mbp::MapCallback map_callback(compat::for_prediction(&node), impl_->state);
  map_callback.mapCallback(
    compat::const_message<autoware_map_msgs::msg::LaneletMapBin>(
      std::make_shared<const autoware_map_msgs::msg::LaneletMapBin>(map)));
#ifdef LR_MBP_PRIORITY
  if (impl_->stop_predictor) {
    impl_->stop_predictor->setLaneletMap(impl_->state.lanelet_map_ptr);  // as MapCallback does
  }
#endif
}

Prediction::~Prediction() = default;

PredictedObjects Prediction::predict(
  const TrackedObjects & objects, const TrafficLightGroupArray * traffic_signals,
  std::int64_t ros_time_ns)
{
  impl_->set_time(ros_time_ns);
  return impl_->predict(objects, traffic_signals);
}

const visualization_msgs::msg::MarkerArray & Prediction::debug_markers() const
{
  return impl_->debug_markers;
}
}  // namespace lockstep_runner
