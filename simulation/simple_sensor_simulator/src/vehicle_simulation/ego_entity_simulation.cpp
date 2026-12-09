// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <algorithm>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <concealer/autoware_universe.hpp>
#include <filesystem>
#include <geometry/quaternion/euler_to_quaternion.hpp>
#include <geometry/quaternion/get_rotation.hpp>
#include <geometry/quaternion/get_rotation_matrix.hpp>
#include <geometry/quaternion/quaternion_to_euler.hpp>
#include <geometry/transform.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <simple_sensor_simulator/vehicle_simulation/ego_entity_simulation.hpp>
#include <traffic_simulator/helper/helper.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>
#include <traffic_simulator/utils/pose.hpp>
#include <type_traits>
#include <utility>

namespace
{
/// @note rosbag2_storage::SerializedBagMessage renamed `time_stamp` (Humble) to `recv_timestamp`
/// (Jazzy and later). Detect the available member at compile time so this file builds on both.
template <typename T, typename = void>
struct has_recv_timestamp : std::false_type
{
};
template <typename T>
struct has_recv_timestamp<T, std::void_t<decltype(std::declval<T>().recv_timestamp)>>
: std::true_type
{
};

template <typename T>
auto bagMessageTimestamp(const T & message)
{
  if constexpr (has_recv_timestamp<T>::value) {
    return message.recv_timestamp;
  } else {
    return message.time_stamp;
  }
}
}  // namespace

namespace vehicle_simulation
{
auto toString(const VehicleModelType) -> std::string;

EgoEntitySimulation::EgoEntitySimulation(
  const traffic_simulator_msgs::msg::EntityStatus & initial_status,
  const traffic_simulator_msgs::msg::VehicleParameters & parameters, double step_time,

  const rclcpp::Parameter & use_sim_time, const bool consider_acceleration_by_road_slope)
: autoware(std::make_unique<concealer::AutowareUniverse>(
    // EXTERNAL modes use an external node (Godot / autoware_perfect_tracker) to publish
    // localization topics directly, so concealer must not publish them.
    // simulate_localization=false redirects concealer's publishers to debug topics.
    (getVehicleModelType() == VehicleModelType::EXTERNAL ||
     getVehicleModelType() == VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER)
      ? false
      : common::getParameter<bool>("simulate_localization"))),
  vehicle_model_type_(getVehicleModelType()),
  wheel_base_(common::getParameter(
    "wheel_base", parameters.axles.front_axle.position_x - parameters.axles.rear_axle.position_x)),
  vehicle_model_ptr_(makeSimulationModel(vehicle_model_type_, step_time, parameters)),
  status_(initial_status, std::nullopt),
  initial_pose_(status_.getMapPose()),
  initial_rotation_matrix_(math::geometry::getRotationMatrix(initial_pose_.orientation)),
  consider_acceleration_by_road_slope_(consider_acceleration_by_road_slope),
  vehicle_parameters(parameters)
{
  setStatus(initial_status);
  autoware->set_parameter(use_sim_time);

  if (
    vehicle_model_type_ == VehicleModelType::EXTERNAL ||
    vehicle_model_type_ == VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER) {
    initializeExternalMode();
  } else if (vehicle_model_type_ == VehicleModelType::PERFECT_TRAJECTORY_TRACKER) {
    initializePerfectTrajectoryFollowerMode();
  }
}

void EgoEntitySimulation::initializePerfectTrajectoryFollowerMode()
{
  perfect_tracker_model_ =
    dynamic_cast<SimModelPerfectTrajectoryTracker *>(vehicle_model_ptr_.get());
  perfect_tracker_model_->setInitialReference(initial_pose_, initial_rotation_matrix_);
}

void EgoEntitySimulation::initializeExternalMode()
{
  external_model_ = dynamic_cast<SimModelExternal *>(vehicle_model_ptr_.get());

  ego_accel_sub_.emplace("/localization/acceleration", rclcpp::QoS(1), *autoware);

  ego_odometry_sub_.emplace(
    "/localization/kinematic_state", rclcpp::QoS(1), *autoware,
    [this](const nav_msgs::msg::Odometry & msg) { onKinematicState(msg); });

  // /initialpose3d is the only SS2 → Godot bridge for placing the ego at the scenario's
  // start pose. Autoware's /api/localization/initialize service targets Autoware's own
  // localization stack and does not reach Godot.
  external_initial_pose_pub_ =
    autoware->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose3d", rclcpp::QoS(1).transient_local().reliable());

  external_initial_pose_msg_.header.frame_id = "map";
  external_initial_pose_msg_.pose.pose = initial_pose_;

  carla_ready_sub_.emplace(
    "/carla_bridge/ready", rclcpp::QoS(1).transient_local().reliable(), *autoware,
    [this](const std_msgs::msg::Empty & msg) { onCarlaReady(msg); });

  RCLCPP_INFO(
    autoware->get_logger(),
    "Waiting for first /localization/kinematic_state or from external simulator  (%s). "
    "initial_pose: x=%.3f y=%.3f z=%.3f",
    toString(vehicle_model_type_).c_str(), initial_pose_.position.x, initial_pose_.position.y,
    initial_pose_.position.z);
}

void EgoEntitySimulation::onCarlaReady(const std_msgs::msg::Empty &)
{
  if (not godot_ready_) {
    godot_ready_ = true;
    external_initial_pose_msg_.header.stamp = autoware->get_clock()->now();
    external_initial_pose_pub_->publish(external_initial_pose_msg_);
    RCLCPP_INFO(
      autoware->get_logger(),
      "/carla_bridge/ready received; CARLA is up. "
      "Published /initialpose3d; engage will be driven by openscenario_interpreter.");
  }
}

void EgoEntitySimulation::onKinematicState(const nav_msgs::msg::Odometry & msg)
{
  const auto relative = math::geometry::getRelativePose(initial_pose_, msg.pose.pose);
  const double relative_yaw = math::geometry::convertQuaternionToEulerAngle(relative.orientation).z;

  const double latest_ax = (*ego_accel_sub_)().accel.accel.linear.x;
  external_model_->setExternalState(
    relative.position.x, relative.position.y, relative_yaw, msg.twist.twist.linear.x,
    msg.twist.twist.linear.y, latest_ax, msg.twist.twist.angular.z, 0.0);

  if (not godot_ready_) {
    godot_ready_ = true;
    external_initial_pose_msg_.header.stamp = autoware->get_clock()->now();
    external_initial_pose_pub_->publish(external_initial_pose_msg_);
    RCLCPP_INFO(
      autoware->get_logger(),
      "First /localization/kinematic_state received; external simulator is ready. "
      "Published /initialpose3d; engage will be driven by openscenario_interpreter.");
  }
}

auto toString(const VehicleModelType datum) -> std::string
{
#define BOILERPLATE(IDENTIFIER)      \
  case VehicleModelType::IDENTIFIER: \
    return #IDENTIFIER

  switch (datum) {
    BOILERPLATE(DELAY_STEER_ACC);
    BOILERPLATE(DELAY_STEER_ACC_GEARED);
    BOILERPLATE(DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER);
    BOILERPLATE(DELAY_STEER_ACC_GEARED_WO_FALL_GUARD);
    BOILERPLATE(DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE);
    BOILERPLATE(DELAY_STEER_MAP_ACC_GEARED);
    BOILERPLATE(DELAY_STEER_VEL);
    BOILERPLATE(EXTERNAL);
    BOILERPLATE(EXTERNAL_PERFECT_TRAJECTORY_TRACKER);
    BOILERPLATE(IDEAL_STEER_ACC);
    BOILERPLATE(IDEAL_STEER_ACC_GEARED);
    BOILERPLATE(IDEAL_STEER_VEL);
    BOILERPLATE(PERFECT_TRAJECTORY_TRACKER);
  }

#undef BOILERPLATE

  THROW_SIMULATION_ERROR("Unsupported vehicle model type, failed to convert to string");
}

auto EgoEntitySimulation::getVehicleModelType() -> VehicleModelType
{
  const auto vehicle_model_type = common::getRequiredParameter<std::string>("vehicle_model_type");

  static const std::unordered_map<std::string, VehicleModelType> table{
    {"DELAY_STEER_ACC", VehicleModelType::DELAY_STEER_ACC},
    {"DELAY_STEER_ACC_GEARED", VehicleModelType::DELAY_STEER_ACC_GEARED},
    {"DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER",
     VehicleModelType::DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER},
    {"DELAY_STEER_ACC_GEARED_WO_FALL_GUARD",
     VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD},
    {"DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE",
     VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE},
    {"DELAY_STEER_MAP_ACC_GEARED", VehicleModelType::DELAY_STEER_MAP_ACC_GEARED},
    {"DELAY_STEER_VEL", VehicleModelType::DELAY_STEER_VEL},
    {"EXTERNAL", VehicleModelType::EXTERNAL},
    {"EXTERNAL_PERFECT_TRAJECTORY_TRACKER", VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER},
    {"IDEAL_STEER_ACC", VehicleModelType::IDEAL_STEER_ACC},
    {"IDEAL_STEER_ACC_GEARED", VehicleModelType::IDEAL_STEER_ACC_GEARED},
    {"IDEAL_STEER_VEL", VehicleModelType::IDEAL_STEER_VEL},
    {"PERFECT_TRAJECTORY_TRACKER", VehicleModelType::PERFECT_TRAJECTORY_TRACKER},
  };

  const auto iter = table.find(vehicle_model_type);

  if (iter != std::end(table)) {
    return iter->second;
  } else {
    THROW_SEMANTIC_ERROR("Unsupported vehicle_model_type ", vehicle_model_type, " specified");
  }
}

auto EgoEntitySimulation::makeSimulationModel(
  const VehicleModelType vehicle_model_type, const double step_time,
  const traffic_simulator_msgs::msg::VehicleParameters & parameters)
  -> const std::shared_ptr<SimModelInterface>
{
  // clang-format off
  const auto acc_time_constant          = common::getRequiredParameter<double     >("acc_time_constant"           );
  const auto acc_time_delay             = common::getRequiredParameter<double     >("acc_time_delay"              );
  const auto acceleration_map_path      = common::getRequiredParameter<std::string>("acceleration_map_path"       );
  const auto debug_acc_scaling_factor   = common::getRequiredParameter<double     >("debug_acc_scaling_factor"    );
  const auto debug_steer_scaling_factor = common::getRequiredParameter<double     >("debug_steer_scaling_factor"  );
  const auto brake_time_constant        = common::getParameter                     ("brake_time_constant",        acc_time_constant);
  const auto brake_time_delay           = common::getParameter                     ("brake_time_delay",           acc_time_delay);
  const auto debug_brake_scaling_factor = common::getParameter                     ("debug_brake_scaling_factor", debug_acc_scaling_factor);
  const auto k_us                       = common::getParameter                     ("k_us",                       0.0);
  const auto steer_bias                 = common::getRequiredParameter<double     >("steer_bias"                  );
  const auto steer_dead_band            = common::getRequiredParameter<double     >("steer_dead_band"             );
  const auto steer_lim                  = common::getParameter                     ("steer_lim",                  parameters.axles.front_axle.max_steering);
  const auto steer_rate_lim             = common::getRequiredParameter<double     >("steer_rate_lim"              );
  const auto steer_time_constant        = common::getRequiredParameter<double     >("steer_time_constant"         );
  const auto steer_time_delay           = common::getRequiredParameter<double     >("steer_time_delay"            );
  const auto vel_lim                    = common::getParameter                     ("vel_lim",                    parameters.performance.max_speed);
  const auto vel_rate_lim               = common::getParameter                     ("vel_rate_lim",               parameters.performance.max_acceleration);
  const auto vel_time_constant          = common::getRequiredParameter<double     >("vel_time_constant"           );
  const auto vel_time_delay             = common::getRequiredParameter<double     >("vel_time_delay"              );
  const auto wheel_base                 = common::getParameter                     ("wheel_base",                 parameters.axles.front_axle.position_x - parameters.axles.rear_axle.position_x);
  // clang-format on

  switch (vehicle_model_type) {
    case VehicleModelType::DELAY_STEER_ACC:
      return std::make_shared<SimModelDelaySteerAcc>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, acc_time_delay,
        acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
        debug_acc_scaling_factor, debug_steer_scaling_factor);

    case VehicleModelType::DELAY_STEER_ACC_GEARED:
      return std::make_shared<SimModelDelaySteerAccGeared>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, acc_time_delay,
        acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
        debug_acc_scaling_factor, debug_steer_scaling_factor);

    case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD:
      return std::make_shared<
        autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedWoFallGuard>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, acc_time_delay,
        acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band, steer_bias,
        debug_acc_scaling_factor, debug_steer_scaling_factor, k_us);

    case VehicleModelType::DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER: {
      // 差分はステア・加速度の遅延が full-RHS（状態フィードバックも t-d）になる点。
      // 全遅延が 0 なら wo_fall_guard と bit 一致。
      // このモデルのみチューニングパラメータを delay_steer_acc_geared_for_diffusion_planner.version /
      // delay_steer_acc_geared_for_diffusion_planner.v{N}.* というバージョン名前空間から読む。
      const auto delay_steer_acc_geared_for_diffusion_planner_version =
        common::getParameter<int>("delay_steer_acc_geared_for_diffusion_planner.version", 1);
      const auto ns = "delay_steer_acc_geared_for_diffusion_planner.v" +
                      std::to_string(delay_steer_acc_geared_for_diffusion_planner_version) + ".";
      auto model = std::make_shared<
        autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedForDiffusionPlanner>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time,
        common::getParameter<double>(ns + "acc_time_delay", 0.1),
        common::getParameter<double>(ns + "acc_time_constant", 0.1),
        common::getParameter<double>(ns + "steer_time_delay", 0.24),
        common::getParameter<double>(ns + "steer_time_constant", 0.27),
        common::getParameter<double>(ns + "steer_dead_band", 0.0),
        common::getParameter<double>(ns + "steer_bias", 0.0),
        common::getParameter<double>(ns + "debug_acc_scaling_factor", 1.0),
        common::getParameter<double>(ns + "debug_steer_scaling_factor", 1.0),
        common::getParameter<double>(ns + "k_us", 0.0),
        common::getParameter<double>(ns + "xy_heading_rate_coeff", 0.0),
        common::getParameter<bool>(ns + "use_rk4", false));
      model->setStartDeadTime(common::getParameter<double>(ns + "start_dead_time", 0.0));
      model->setFirstStartDeadTime(common::getParameter<double>(ns + "first_start_dead_time", 0.0));
      model->setStateFeedbackDelay(common::getParameter<bool>(ns + "state_feedback_delay", true));
      model->setStructure(
        common::getParameter<double>(ns + "yaw_steer_time_constant", 0.0),
        common::getParameter<double>(ns + "yaw_steer_time_constant_per_speed", 0.0),
        common::getParameter<double>(ns + "course_lead_time", 0.0),
        common::getParameter<double>(ns + "steer_us_comp", 0.0),
        common::getParameter<double>(ns + "decel_scaling_factor", -1.0),
        common::getParameter<double>(ns + "decel_time_constant", -1.0));
      return model;
    }

    case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE:
      return std::make_shared<autoware::simulator::simple_planning_simulator::
                                SimModelDelaySteerAccGearedWoFallGuardSeparateBrake>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, acc_time_delay,
        acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band, steer_bias,
        debug_acc_scaling_factor, debug_steer_scaling_factor, k_us, brake_time_delay,
        brake_time_constant, debug_brake_scaling_factor);

    case VehicleModelType::DELAY_STEER_MAP_ACC_GEARED:
      if (!std::filesystem::exists(acceleration_map_path)) {
        throw std::runtime_error(
          "`acceleration_map_path` parameter is necessary for `DELAY_STEER_MAP_ACC_GEARED` "
          "simulator model, but " +
          acceleration_map_path +
          " does not exist. Please confirm that the parameter is set correctly.");
      }
      return std::make_shared<SimModelDelaySteerMapAccGeared>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, acc_time_delay,
        acc_time_constant, steer_time_delay, steer_time_constant, acceleration_map_path);
    case VehicleModelType::DELAY_STEER_VEL:
      return std::make_shared<SimModelDelaySteerVel>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheel_base, step_time, vel_time_delay,
        vel_time_constant, steer_time_delay, steer_time_constant, steer_dead_band);

    case VehicleModelType::IDEAL_STEER_ACC:
      return std::make_shared<SimModelIdealSteerAcc>(wheel_base);

    case VehicleModelType::IDEAL_STEER_ACC_GEARED:
      return std::make_shared<SimModelIdealSteerAccGeared>(wheel_base);

    case VehicleModelType::EXTERNAL:
    case VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER:
      return std::make_shared<SimModelExternal>();

    case VehicleModelType::IDEAL_STEER_VEL:
      return std::make_shared<SimModelIdealSteerVel>(wheel_base);

    case VehicleModelType::PERFECT_TRAJECTORY_TRACKER: {
      const auto delay_time_sec = common::getParameter("perfect_tracker_delay_time_sec", 0.0);
      return std::make_shared<SimModelPerfectTrajectoryTracker>(delay_time_sec);
    }

    default:
      THROW_SEMANTIC_ERROR(
        "Unsupported vehicle_model_type ", toString(vehicle_model_type), " specified");
  }
}

auto EgoEntitySimulation::setAutowareStatus() -> void
{
  autoware->current_acceleration.store([this]() {
    geometry_msgs::msg::Accel message;
    message.linear.x = vehicle_model_ptr_->getAx();
    message.linear.y = vehicle_model_ptr_->getWz() * vehicle_model_ptr_->getVx();
    return message;
  }());

  autoware->current_pose.store(status_.getMapPose());

  autoware->current_twist.store(getCurrentTwist());

  autoware->current_steering_tire_angle.store(static_cast<float>(vehicle_model_ptr_->getSteer()));
}

void EgoEntitySimulation::requestSpeedChange(double value)
{
  // Start at zero, so anything the branches below do not set is zero and not garbage.
  Eigen::VectorXd v = Eigen::VectorXd::Zero(vehicle_model_ptr_->getDimX());

  switch (vehicle_model_type_) {
    case VehicleModelType::DELAY_STEER_ACC:
    case VehicleModelType::DELAY_STEER_ACC_GEARED:
    case VehicleModelType::DELAY_STEER_MAP_ACC_GEARED:
      v << 0, 0, 0, value, 0, 0;
      break;

    case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD:
    case VehicleModelType::DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER:
      v << 0, 0, 0, value, 0, 0, 0;
      break;

    case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE:
      v << 0, 0, 0, value, 0, 0, 0, 0;
      break;

    case VehicleModelType::IDEAL_STEER_ACC:
    case VehicleModelType::IDEAL_STEER_ACC_GEARED:
      v << 0, 0, 0, value;
      break;

    case VehicleModelType::IDEAL_STEER_VEL:
      v << 0, 0, 0;
      break;

    case VehicleModelType::DELAY_STEER_VEL:
      v << 0, 0, 0, value, 0;
      break;

    case VehicleModelType::EXTERNAL:
    case VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER:
      // Speed is controlled by the external simulator; initial speed setting is ignored.
      return;

    case VehicleModelType::PERFECT_TRAJECTORY_TRACKER:
      // Speed is derived from the trajectory; initial speed setting is ignored.
      return;

    default:
      THROW_SEMANTIC_ERROR(
        "Unsupported simulation model ", toString(vehicle_model_type_), " specified");
  }

  vehicle_model_ptr_->setState(v);
}

auto EgoEntitySimulation::setReplaySteering(
  const std::string & bag_path, const double replay_start_time) -> void
{
  constexpr auto topic = "/vehicle/status/steering_status";
  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path;
  reader.open(storage_options);
  const auto starting_time_ns =
    static_cast<int64_t>(reader.get_metadata().starting_time.time_since_epoch().count());
  const auto replay_start_time_ns = static_cast<int64_t>(replay_start_time * 1e9);
  rosbag2_storage::StorageFilter storage_filter;
  storage_filter.topics = {topic};
  reader.set_filter(storage_filter);
  rclcpp::Serialization<autoware_vehicle_msgs::msg::SteeringReport> serialization;
  replay_steering_.clear();
  while (reader.has_next()) {
    const auto bag_message = reader.read_next();
    const rclcpp::SerializedMessage serialized_message(*bag_message->serialized_data);
    autoware_vehicle_msgs::msg::SteeringReport report;
    serialization.deserialize_message(&serialized_message, &report);
    replay_steering_.emplace_back(
      bagMessageTimestamp(*bag_message) - starting_time_ns - replay_start_time_ns,
      report.steering_tire_angle);
  }
  std::stable_sort(
    replay_steering_.begin(), replay_steering_.end(),
    [](const auto & a, const auto & b) { return a.first < b.first; });
  RCLCPP_INFO_STREAM(
    rclcpp::get_logger("simple_sensor_simulator.ego_entity_simulation"),
    "Loaded " << replay_steering_.size() << " " << topic << " samples from " << bag_path);
}

auto EgoEntitySimulation::replaySteeringAt(const double scenario_time) const
  -> std::optional<double>
{
  if (replay_steering_.empty()) {
    return std::nullopt;
  }
  const auto time_ns = static_cast<int64_t>(scenario_time * 1e9);
  const auto upper = std::upper_bound(
    replay_steering_.begin(), replay_steering_.end(), time_ns,
    [](int64_t value, const auto & element) { return value < element.first; });
  if (upper == replay_steering_.begin()) {
    return upper->second;
  }
  if (upper == replay_steering_.end()) {
    return replay_steering_.back().second;
  }
  const auto & previous = *std::prev(upper);
  const auto t = static_cast<double>(time_ns - previous.first) /
                 static_cast<double>(upper->first - previous.first);
  return previous.second + (upper->second - previous.second) * t;
}

auto EgoEntitySimulation::overwrite(
  const traffic_simulator_msgs::msg::EntityStatus & status, const double current_time,
  const double step_time, const bool is_npc_logic_started) -> void
{
  using math::geometry::convertQuaternionToEulerAngle;
  using math::geometry::getRotationMatrix;

  constexpr double min_linear_velocity_for_steer_calculation = 1e-9;

  autoware->rethrow();

  /*
     SimModelInterface only supports 2D, therefore the position in Oz is
     considered unchangeable and stored in an additional variable
     world_relative_position_ that is used in calculations.
  */
  world_relative_position_ =
    initial_rotation_matrix_.transpose() * Eigen::Vector3d(
                                             status.pose.position.x - initial_pose_.position.x,
                                             status.pose.position.y - initial_pose_.position.y,
                                             status.pose.position.z - initial_pose_.position.z);

  if (is_npc_logic_started) {
    const auto yaw = [&]() {
      const auto q = Eigen::Quaterniond(
        initial_rotation_matrix_.transpose() * getRotationMatrix(status.pose.orientation));
      geometry_msgs::msg::Quaternion relative_orientation;
      relative_orientation.x = q.x();
      relative_orientation.y = q.y();
      relative_orientation.z = q.z();
      relative_orientation.w = q.w();
      return convertQuaternionToEulerAngle(relative_orientation).z;
    }();

    /// @note Zero() is mandatory: a default-constructed VectorXd is uninitialized, and any
    /// state index not explicitly seeded below would inject heap garbage into the vehicle
    /// model. With DELAY_STEER_ACC_GEARED_WO_FALL_GUARD this manifested as PEDAL_ACCX stuck
    /// at the saturation bound (vx_rate_lim) and the ego running away at full acceleration
    /// while ignoring brake commands (2026-06-11).
    switch (Eigen::VectorXd state = Eigen::VectorXd::Zero(vehicle_model_ptr_->getDimX());
            vehicle_model_type_) {
      case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD:
      case VehicleModelType::DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER:
        // state: [X, Y, YAW, VX, STEER, ACCX, PEDAL_ACCX]; seed the pedal acceleration
        // state with the measured acceleration so the post-replay integration continues
        // from the observed motion.
        state(6) = status.action_status.accel.linear.x;
        [[fallthrough]];

      case VehicleModelType::DELAY_STEER_ACC:
      case VehicleModelType::DELAY_STEER_ACC_GEARED:
      case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE:
      case VehicleModelType::DELAY_STEER_MAP_ACC_GEARED:
        state(5) = status.action_status.accel.linear.x;
        [[fallthrough]];

      case VehicleModelType::DELAY_STEER_VEL:
        if (const auto steer = replaySteeringAt(current_time)) {
          state(4) = *steer;
        } else if (
          std::abs(status.action_status.twist.linear.x) <
          min_linear_velocity_for_steer_calculation) {
          state(4) = 0.0;
        } else {
          state(4) = std::atan(
            (status.action_status.twist.angular.z * wheel_base_) /
            status.action_status.twist.linear.x);
        }
        [[fallthrough]];

      case VehicleModelType::IDEAL_STEER_ACC:
      case VehicleModelType::IDEAL_STEER_ACC_GEARED:
        state(3) = status.action_status.twist.linear.x;
        [[fallthrough]];

      case VehicleModelType::IDEAL_STEER_VEL:
        state(0) = world_relative_position_.x();
        state(1) = world_relative_position_.y();
        state(2) = yaw;
        vehicle_model_ptr_->setState(state);
        if (
          const auto model = std::dynamic_pointer_cast<
            autoware::simulator::simple_planning_simulator::SimModelDelaySteerAccGearedForDiffusionPlanner>(
            vehicle_model_ptr_)) {
          if (const auto steer = replaySteeringAt(current_time)) {
            model->holdSteer(*steer);
          } else {
            model->syncYawSteer();
          }
        }
        break;

      case VehicleModelType::EXTERNAL:
      case VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER:
        external_model_->setExternalState(
          world_relative_position_.x(), world_relative_position_.y(), yaw,
          status.action_status.twist.linear.x, status.action_status.twist.linear.y,
          status.action_status.accel.linear.x, status.action_status.twist.angular.z, 0.0);
        break;

      case VehicleModelType::PERFECT_TRAJECTORY_TRACKER:
        // Trajectory drives state updates; external pose overwrite is intentionally ignored
        // to preserve trajectory-based consistency.
        break;

      default:
        THROW_SEMANTIC_ERROR(
          "Unsupported simulation model ", toString(vehicle_model_type_), " specified");
    }
  }
  updateStatus(current_time, step_time);
  updatePreviousValues();
}

void EgoEntitySimulation::update(
  const double current_time, const double step_time, const bool is_npc_logic_started)
{
  using math::geometry::getRotationMatrix;

  autoware->rethrow();

  /*
     SimModelInterface only supports 2D, therefore the position in Oz is
     considered unchangeable and stored in an additional variable
     world_relative_position_ that is used in calculations.
  */
  world_relative_position_ = initial_rotation_matrix_.transpose() *
                             Eigen::Vector3d(
                               status_.getMapPose().position.x - initial_pose_.position.x,
                               status_.getMapPose().position.y - initial_pose_.position.y,
                               status_.getMapPose().position.z - initial_pose_.position.z);

  if (is_npc_logic_started) {
    if (
      vehicle_model_type_ == VehicleModelType::EXTERNAL ||
      vehicle_model_type_ == VehicleModelType::EXTERNAL_PERFECT_TRAJECTORY_TRACKER) {
      // State is updated by the external simulator via ROS 2 subscription callbacks.
      // No Autoware command reading or vehicle model stepping required here.
    } else if (vehicle_model_type_ == VehicleModelType::PERFECT_TRAJECTORY_TRACKER) {
      // Inject the latest trajectory from Autoware and step the model.
      // The model selects the appropriate delayed trajectory internally.
      const auto candidates = autoware->getCandidateTrajectories();
      // Why front() is safe:
      //   - The upstream publisher (autoware_diffusion_planner) pushes exactly
      //     `batch_size` candidates per message; see
      //     https://github.com/tier4/autoware_universe/blob/877d757cacb69243791202112f4d57f607cd5f29/planning/autoware_diffusion_planner/src/diffusion_planner_core.cpp#L341 .
      //   - The default `batch_size: 1` is declared in
      //     https://github.com/tier4/autoware_universe/blob/877d757cacb69243791202112f4d57f607cd5f29/planning/autoware_diffusion_planner/config/diffusion_planner.param.yaml#L10
      //     of the same repository, so the array degenerates to a single element.
      //   - Empirically confirmed by sampling 50 consecutive messages of
      //     /planning/generator/diffusion_planner/candidate_trajectories from the
      //     real rosbag: n_candidates is constantly 1
      //     and generator_name is constantly "DiffusionPlanner_batch_0".
      // If batch_size is ever raised above 1, front() picks an arbitrary sample
      // and this selection policy must be revisited (e.g. choose by generator_id
      // or by an external scoring topic).
      if (!candidates.candidate_trajectories.empty()) {
        const auto & front = candidates.candidate_trajectories.front();
        const rclcpp::Time stamp(front.header.stamp);
        if (stamp.nanoseconds() > 0) {
          autoware_planning_msgs::msg::Trajectory traj;
          traj.header = front.header;
          traj.points = front.points;
          perfect_tracker_model_->setTrajectory(stamp, traj);
        }
      }
      // Pass the lanelet-corrected initial-frame z so the model's R^T/R roundtrip
      // is exact and the altitude stays on the lanelet spline (same source as all other models).
      perfect_tracker_model_->setStateZInitialFrame(world_relative_position_.z());
      // Forward Autoware's gear command so the tracker can constrain motion
      // direction (e.g. forbid reverse motion while gear is DRIVE). The
      // trajectory's velocity sign is not always consistent with the gear
      // command, so the gear acts as a safety/consistency layer over the
      // trajectory.
      vehicle_model_ptr_->setGear(autoware->getGearCommand().command);
      vehicle_model_ptr_->update(step_time);

    } else {
      Eigen::VectorXd input = Eigen::VectorXd::Zero(vehicle_model_ptr_->getDimU());

      auto acceleration_by_slope = calculateAccelerationBySlope();

      const auto [speed, acceleration, tire_angle, gear_sign, gear_command] =
        autoware->getVehicleCommand();

      if (acceleration < 0.0) {
        RCLCPP_WARN_STREAM_THROTTLE(
          rclcpp::get_logger("ego_entity_simulation"), *autoware->get_clock(), 1000,
          "Negative acceleration received from Autoware: "
            << acceleration << " [m/s^2]. This may cause the vehicle to not move as expected.");
      }

      switch (vehicle_model_type_) {
        case VehicleModelType::DELAY_STEER_ACC:
        case VehicleModelType::DELAY_STEER_ACC_GEARED:
        case VehicleModelType::DELAY_STEER_MAP_ACC_GEARED:
        case VehicleModelType::IDEAL_STEER_ACC:
        case VehicleModelType::IDEAL_STEER_ACC_GEARED:
          input(0) = gear_sign * acceleration + acceleration_by_slope;
          input(1) = tire_angle;
          break;

        case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD:
        case VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE:
        case VehicleModelType::DELAY_STEER_ACC_GEARED_FOR_DIFFUSION_PLANNER:
          input(0) = acceleration;
          input(1) = autoware->getGearCommand().command;
          input(2) = acceleration_by_slope;
          input(3) = tire_angle;
          break;

        case VehicleModelType::DELAY_STEER_VEL:
        case VehicleModelType::IDEAL_STEER_VEL:
          input(0) = speed;
          input(1) = tire_angle;
          break;

        default:
          THROW_SEMANTIC_ERROR(
            "Unsupported vehicle_model_type ", toString(vehicle_model_type_), "specified");
      }

      vehicle_model_ptr_->setGear(gear_command);
      vehicle_model_ptr_->setInput(input);
      vehicle_model_ptr_->update(step_time);
    }
  }
  // only the position in the Oz axis is left unchanged, the rest is taken from SimModelInterface
  world_relative_position_.x() = vehicle_model_ptr_->getX();
  world_relative_position_.y() = vehicle_model_ptr_->getY();
  updateStatus(current_time, step_time);
  updatePreviousValues();
}

auto EgoEntitySimulation::calculateAccelerationBySlope() const -> double
{
  if (vehicle_model_type_ == VehicleModelType::PERFECT_TRAJECTORY_TRACKER) {
    // Slope acceleration is already embedded in trajectory acceleration_mps2.
    return 0.0;
  }
  if (consider_acceleration_by_road_slope_ && status_.isInLanelet()) {
    constexpr double gravity_acceleration = -9.81;
    /// @todo why there is a need to recalculate orientation using getLaneletPose?
    /// status_.getMapPose().orientation already contains the orientation
    const double ego_pitch_angle =
      math::geometry::convertQuaternionToEulerAngle(
        traffic_simulator::lanelet_wrapper::pose::toMapPose(status_.getLaneletPose(), true)
          .pose.orientation)
        .y;
    return -std::sin(ego_pitch_angle) * gravity_acceleration;
  } else {
    return 0.0;
  }
}

auto EgoEntitySimulation::getCurrentTwist() const -> geometry_msgs::msg::Twist
{
  geometry_msgs::msg::Twist current_twist;
  current_twist.linear.x = vehicle_model_ptr_->getVx();
  current_twist.angular.z = vehicle_model_ptr_->getWz();
  return current_twist;
}

auto EgoEntitySimulation::getCurrentPose(const double pitch_angle) const -> geometry_msgs::msg::Pose
{
  using math::geometry::operator*;
  const auto relative_position =
    Eigen::Vector3d(initial_rotation_matrix_ * world_relative_position_);
  const auto relative_orientation = math::geometry::convertEulerAngleToQuaternion(
    geometry_msgs::build<geometry_msgs::msg::Vector3>()
      .x(0)
      .y(pitch_angle)
      .z(vehicle_model_ptr_->getYaw()));

  return geometry_msgs::build<geometry_msgs::msg::Pose>()
    .position(geometry_msgs::build<geometry_msgs::msg::Point>()
                .x(initial_pose_.position.x + relative_position(0))
                .y(initial_pose_.position.y + relative_position(1))
                .z(initial_pose_.position.z + relative_position(2)))
    .orientation(initial_pose_.orientation * relative_orientation);
}

auto EgoEntitySimulation::getCurrentAccel(const double step_time) const -> geometry_msgs::msg::Accel
{
  geometry_msgs::msg::Accel accel;
  if (previous_angular_velocity_) {
    accel.linear.x = vehicle_model_ptr_->getAx();
    accel.linear.y = vehicle_model_ptr_->getWz() * vehicle_model_ptr_->getVx();
    accel.angular.z =
      (vehicle_model_ptr_->getWz() - previous_angular_velocity_.value()) / step_time;
  }
  return accel;
}

auto EgoEntitySimulation::getLinearJerk(double step_time) -> double
{
  // FIXME: This seems to be an acceleration, not jerk
  if (previous_linear_velocity_) {
    return (vehicle_model_ptr_->getVx() - previous_linear_velocity_.value()) / step_time;
  } else {
    return 0;
  }
}

auto EgoEntitySimulation::updatePreviousValues() -> void
{
  previous_linear_velocity_ = vehicle_model_ptr_->getVx();
  previous_angular_velocity_ = vehicle_model_ptr_->getWz();
}

auto EgoEntitySimulation::getStatus() const -> const traffic_simulator_msgs::msg::EntityStatus
{
  return static_cast<traffic_simulator_msgs::msg::EntityStatus>(status_);
}

auto EgoEntitySimulation::setStatus(const traffic_simulator_msgs::msg::EntityStatus & status)
  -> void
{
  /// @note The lanelet matching algorithm should be equivalent to the one used in
  /// EgoEntity::setStatus
  const auto unique_route_lanelets =
    traffic_simulator::helper::getUniqueValues(autoware->getRouteLanelets());
  /// @note The offset value has been increased to 1.5 because a value of 1.0 was often insufficient when changing lanes. ( @Hans_Robo )
  const auto matching_distance = std::max(
                                   vehicle_parameters.axles.front_axle.track_width,
                                   vehicle_parameters.axles.rear_axle.track_width) *
                                   0.5 +
                                 1.5;
  /// @note Ego uses the unique_route_lanelets get from Autoware, instead of the current lanelet_id
  /// value from EntityStatus, therefore canonicalization has to be done in advance,
  /// not inside CanonicalizedEntityStatus
  const auto canonicalized_lanelet_pose = traffic_simulator::pose::toCanonicalizedLaneletPose(
    status.pose, status.bounding_box, unique_route_lanelets, false, matching_distance);
  status_.set(traffic_simulator::CanonicalizedEntityStatus(status, canonicalized_lanelet_pose));
  setAutowareStatus();
}

auto EgoEntitySimulation::updateStatus(const double current_time, const double step_time) -> void
{
  auto status = static_cast<traffic_simulator_msgs::msg::EntityStatus>(status_);
  status.time = std::isnan(current_time) ? 0 : current_time;
  status.pose = getCurrentPose(0.0);
  status.action_status.twist = getCurrentTwist();
  status.action_status.accel = getCurrentAccel(step_time);
  status.action_status.linear_jerk = getLinearJerk(step_time);
  setStatus(status);
}
}  // namespace vehicle_simulation
