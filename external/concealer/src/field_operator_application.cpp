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

#include <boost/range/adaptor/sliced.hpp>
#include <concealer/field_operator_application.hpp>
#include <concealer/is_package_exists.hpp>
#include <concealer/member_detector.hpp>
#include <get_parameter/get_parameter.hpp>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <regex>
#include <scenario_simulator_exception/exception.hpp>
#include <system_error>

namespace concealer
{
template <typename T>
auto toModuleType(const std::string & module_name)
{
  static const std::unordered_map<std::string, std::uint8_t> module_type_map = [&]() {
    std::unordered_map<std::string, std::uint8_t> module_type_map;

#define EMPLACE(IDENTIFIER)                                  \
  if constexpr (DetectStaticMember_##IDENTIFIER<T>::value) { \
    module_type_map.emplace(#IDENTIFIER, T::IDENTIFIER);     \
  }                                                          \
  static_assert(true)

    /*
       The following elements are in order of definition in the
       tier4_rtc_msgs/msg/Module.msg file. Of course, unordered_map doesn't
       preserve the insertion order, so the order itself doesn't matter.
    */
    EMPLACE(NONE);
    EMPLACE(LANE_CHANGE_LEFT);
    EMPLACE(LANE_CHANGE_RIGHT);
    EMPLACE(AVOIDANCE_LEFT);
    EMPLACE(AVOIDANCE_RIGHT);
    EMPLACE(GOAL_PLANNER);
    EMPLACE(START_PLANNER);
    EMPLACE(PULL_OUT);
    EMPLACE(TRAFFIC_LIGHT);
    EMPLACE(INTERSECTION);
    EMPLACE(INTERSECTION_OCCLUSION);
    EMPLACE(CROSSWALK);
    EMPLACE(BLIND_SPOT);
    EMPLACE(DETECTION_AREA);
    EMPLACE(NO_STOPPING_AREA);
    EMPLACE(OCCLUSION_SPOT);
    EMPLACE(EXT_REQUEST_LANE_CHANGE_LEFT);
    EMPLACE(EXT_REQUEST_LANE_CHANGE_RIGHT);
    EMPLACE(AVOIDANCE_BY_LC_LEFT);
    EMPLACE(AVOIDANCE_BY_LC_RIGHT);
    EMPLACE(NO_DRIVABLE_LANE);

#undef EMPLACE

    return module_type_map;
  }();

  if (const auto module_type = module_type_map.find(module_name);
      module_type == module_type_map.end()) {
    throw common::Error(
      "Unexpected module name for tier4_rtc_msgs::msg::Module: ", module_name, ".");
  } else {
    return module_type->second;
  }
}

// clang-format off
FieldOperatorApplication::FieldOperatorApplication(const pid_t pid)
: rclcpp::Node("concealer_user", "simulation", rclcpp::NodeOptions().use_global_arguments(false)),
  process_id(pid),
  autoware_shutdown_timeout(common::getParameter<int>("autoware_shutdown_timeout", 20)),
  time_limit(std::chrono::steady_clock::now() + std::chrono::seconds(common::getParameter<int>("initialize_duration"))),
  mrm_behavior_name_source(common::getParameter<std::string>("mrm_behavior_name_source", "legacy")),
  getAutowareState("/autoware/state", rclcpp::QoS(1), *this),
  getCommand("/control/command/control_cmd", rclcpp::QoS(1), *this),
  getCooperateStatusArray("/api/external/get/rtc_status", rclcpp::QoS(1), *this),
  getEmergencyState("/api/external/get/emergency", rclcpp::QoS(1), *this, [this](const auto & message) {
    if (message.emergency) {
      throw common::Error("Emergency state received");
    }
  }),
#if __has_include(<autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>)
  getLocalizationState("/api/localization/initialization_state", rclcpp::QoS(1).transient_local(), *this),
#endif
  getMrmState("/api/fail_safe/mrm_state", rclcpp::QoS(1).transient_local(), *this, [this](const auto & message) {
    /*
       With mrm_behavior_name_source:=description, ignore MRM states received before the names are
       loaded from /api/fail_safe/list_mrm_description.
    */
    const auto mrm_behavior_names = std::atomic_load(&this->mrm_behavior_names);
    if (mrm_behavior_name_source == "description" and not mrm_behavior_names) {
      return;
    }

    auto state_name_of = [](auto state) constexpr {
      switch (state) {
        case MrmState::MRM_FAILED:
          return "MRM_FAILED";
        case MrmState::MRM_OPERATING:
          return "MRM_OPERATING";
        case MrmState::MRM_SUCCEEDED:
          return "MRM_SUCCEEDED";
        case MrmState::NORMAL:
          return "NORMAL";
        case MrmState::UNKNOWN:
          return "UNKNOWN";
        default:
          throw common::Error(
            "Unexpected autoware_adapi_v1_msgs::msg::MrmState::state, number: ", state);
      }
    };

    /*
       mrm_behavior_name_source selects how a behavior number is named.
       - "legacy" (default): use the constants of autoware_adapi_v1_msgs::msg::MrmState
         (e.g. "EMERGENCY_STOP"). These constants are deprecated in favor of the description API.
       - "description": use the names listed by /api/fail_safe/list_mrm_description, which are
         configured by mrm_descriptions of /adapi/node/fail_safe
         (e.g. 11 -> "main_ecu_in_lane_moderate_stop"). MRM states received before the names are
         loaded are ignored (see above). 1 is named "NONE": it is not listed there, because it is
         the behavior while no MRM is running (NoneBehavior of autoware_driving_mode_manager).
         Any other behavior that is not listed there is an error.
    */
    auto behavior_name_of = [this, &mrm_behavior_names](auto behavior) -> std::string {
      if (mrm_behavior_name_source == "description") {
        if (const auto name = mrm_behavior_names->find(behavior);
            name != mrm_behavior_names->end()) {
          return name->second;
        } else if (behavior == 1) {
          return "NONE";
        } else {
          throw common::Error(
            "MRM behavior ", behavior,
            " is not listed by /api/fail_safe/list_mrm_description (mrm_descriptions of "
            "/adapi/node/fail_safe).");
        }
      }
      if constexpr (DetectStaticMember_COMFORTABLE_STOP<MrmState>::value) {
        if (behavior == MrmState::COMFORTABLE_STOP) {
          return "COMFORTABLE_STOP";
        }
      }
      if constexpr (DetectStaticMember_EMERGENCY_STOP<MrmState>::value) {
        if (behavior == MrmState::EMERGENCY_STOP) {
          return "EMERGENCY_STOP";
        }
      }
      if constexpr (DetectStaticMember_NONE<MrmState>::value) {
        if (behavior == MrmState::NONE) {
          return "NONE";
        }
      }
      if constexpr (DetectStaticMember_UNKNOWN<MrmState>::value) {
        if (behavior == MrmState::UNKNOWN) {
          return "UNKNOWN";
        }
      }
      if constexpr (DetectStaticMember_PULL_OVER<MrmState>::value) {
        if (behavior == MrmState::PULL_OVER) {
          return "PULL_OVER";
        }
      }
      throw common::Error(
        "Unexpected autoware_adapi_v1_msgs::msg::MrmState::behavior, number: ", behavior);
    };

    minimum_risk_maneuver_state = state_name_of(message.state);
    minimum_risk_maneuver_behavior = behavior_name_of(message.behavior);
  }),
#if __has_include(<autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>)
  getOperationModeState("/api/operation_mode/state", rclcpp::QoS(1).transient_local(), *this),
#endif
  getPathWithLaneId("/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id", rclcpp::QoS(1), *this),
#if __has_include(<autoware_adapi_v1_msgs/msg/route_state.hpp>)
  getRouteState("/api/routing/state", rclcpp::QoS(1).transient_local(), *this),
#endif
  getTurnIndicatorsCommand("/control/command/turn_indicators_cmd", rclcpp::QoS(1), *this),
  requestClearRoute("/api/routing/clear_route", *this),
  requestCooperateCommands("/api/external/set/rtc_commands", *this),
  requestEngage("/api/external/set/engage", *this),
  requestInitialPose("/api/localization/initialize", *this, [] {
    if (const auto timeout = common::getRequiredParameter<int>("initialize_localization");
        0 < timeout) {
      return std::chrono::seconds(timeout);
    } else {
      throw common::SemanticError(
        "initialize_localization must be greater than 0 seconds; got ", timeout);
    }
  }()),
  // NOTE: routing takes a long time to return. But the specified duration is not decided by any technical reasons.
  requestSetRoute("/api/routing/set_route", *this, std::chrono::seconds(10)),
  requestSetRoutePoints("/api/routing/set_route_points", *this, std::chrono::seconds(10)),
  requestSetRtcAutoMode("/api/external/set/rtc_auto_mode", *this),
  requestSetVelocityLimit("/api/autoware/set/velocity_limit", *this),
  requestEnableAutowareControl("/api/operation_mode/enable_autoware_control", *this),
  requestChangeToStop("/api/operation_mode/change_to_stop", *this),
  requestListMrmDescription("/api/fail_safe/list_mrm_description", *this)
// clang-format on
{
  executor.add_node(get_node_base_interface());

  /*
     In case of reusing the same Autoware instance for multiple scenarios (launch_autoware:=False),
     we need to ensure that Autoware is in a safe STOP state before starting the next scenario.
     Without this, Autoware may start driving unexpectedly when the next scenario starts.
  */
  task_queue.delay([this] {
    /*
       To ensure that Autoware is in a safe state, request to change to stop.
       Ideally, we should check the operation state and only request if it's not already in STOP mode.
       TODO: Implement state check to avoid unnecessary requests (when LegacyAutowareState is being refactored).
    */
    requestChangeToStop(std::make_shared<ChangeOperationMode::Request>(), 30);
  });
}

FieldOperatorApplication::~FieldOperatorApplication()
{
  if (process_id) {
    const auto sigset = [this]() {
      if (auto signal_set = sigset_t();
          sigemptyset(&signal_set) or sigaddset(&signal_set, SIGCHLD)) {
        RCLCPP_ERROR_STREAM(get_logger(), std::system_error(errno, std::system_category()).what());
        std::exit(EXIT_FAILURE);
      } else if (auto error = pthread_sigmask(SIG_BLOCK, &signal_set, nullptr)) {
        RCLCPP_ERROR_STREAM(get_logger(), std::system_error(error, std::system_category()).what());
        std::exit(EXIT_FAILURE);
      } else {
        return signal_set;
      }
    }();

    const auto timeout = [this]() {
      auto timeout = timespec();
      /*
         The deadline for the Autoware launch process to exit by itself. The
         deadline must sit between the escalation `ros2 launch` applies to the
         Autoware nodes (10 seconds) and `sigterm_timeout`, the escalation
         ROS 2 launch applies to this process (30 seconds in the launch
         files), or the fallback below never runs.

         Read in the constructor: `common::getParameter` can throw, and a
         destructor is implicitly noexcept.
      */
      timeout.tv_sec = autoware_shutdown_timeout.count();
      timeout.tv_nsec = 0;
      return timeout;
    }();

    if (::kill(process_id, SIGINT) < 0) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "SIGINT to the Autoware launch process "
                        << process_id
                        << " failed: " << std::system_error(errno, std::system_category()).what());
    } else {
      RCLCPP_INFO_STREAM(
        get_logger(), "Sent SIGINT to the Autoware launch process "
                        << process_id << ", waiting " << timeout.tv_sec << " seconds.");
    }

    if (sigtimedwait(&sigset, nullptr, &timeout) < 0) {
      switch (errno) {
        case EINTR:
          /*
             The wait was interrupted by an unblocked, caught signal. It shall
             be documented in system documentation whether this error causes
             these functions to fail.
          */
          RCLCPP_ERROR_STREAM(
            get_logger(),
            "The wait for Autoware launch process termination was interrupted by an unblocked, "
            "caught signal.");
          break;

        case EAGAIN:
          /*
             No signal specified by set was generated within the specified
             timeout period.
          */
          RCLCPP_ERROR_STREAM(get_logger(), "Autoware launch process does not respond. Kill it.");
          if (::killpg(process_id, SIGKILL) < 0) {
            RCLCPP_ERROR_STREAM(
              get_logger(),
              "killpg failed: " << std::system_error(errno, std::system_category()).what());
          }
          break;

        default:
        case EINVAL:
          /*
             The timeout argument specified a tv_nsec value less than zero or
             greater than or equal to 1000 million.
          */
          RCLCPP_ERROR_STREAM(
            get_logger(),
            "The parameter autoware_shutdown_timeout specified a value less than zero or greater "
            "than or equal to 1000 million.");
          break;
      }
    }

    if (int status = 0; waitpid(process_id, &status, 0) < 0) {
      if (errno == ECHILD) {
        RCLCPP_ERROR_STREAM(
          get_logger(), "Try to wait for the autoware process but it was already exited.");
      } else {
        RCLCPP_ERROR_STREAM(get_logger(), std::system_error(errno, std::system_category()).what());
      }
    } else {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "The Autoware launch process " << process_id << " exited with status " << status << ".");
    }

    process_id = 0;
  }

  finalized.store(true);
}

auto FieldOperatorApplication::clearRoute() -> void
{
  task_queue.delay([this] {
    /*
       Since this service tends to be available long after the launch of
       Autoware, set the attempts_count to a high value. There is no technical
       basis for the number 30.
    */
    requestClearRoute(std::make_shared<ClearRoute::Request>(), 30);
  });
}

auto FieldOperatorApplication::enableAutowareControl() -> void
{
  task_queue.delay([this]() {
    auto request = std::make_shared<ChangeOperationMode::Request>();
    requestEnableAutowareControl(request, 30);
  });
}

auto FieldOperatorApplication::engage() -> void
{
  task_queue.delay([this]() {
    switch (const auto state = getLegacyAutowareState(); state.value) {
      default:
        throw common::AutowareError(
          "The simulator attempted to request Autoware to engage, but was aborted because "
          "Autoware's current state is ",
          state, ".");
      case LegacyAutowareState::initializing:
        // The initial pose has been sent but has not yet reached Autoware.
        waitForAutowareStateToBe(
          LegacyAutowareState::initializing, LegacyAutowareState::waiting_for_route);
        [[fallthrough]];
      case LegacyAutowareState::waiting_for_route:
        // The route has been sent but has not yet reached Autoware.
        waitForAutowareStateToBe(
          LegacyAutowareState::waiting_for_route, LegacyAutowareState::planning);
        [[fallthrough]];
      case LegacyAutowareState::planning:
        waitForAutowareStateToBe(
          LegacyAutowareState::planning, LegacyAutowareState::waiting_for_engage);
        [[fallthrough]];
      case LegacyAutowareState::waiting_for_engage:
        requestEngage(
          [&]() {
            auto request = std::make_shared<Engage::Request>();
            request->engage = true;
            return request;
          }(),
          30);
        waitForAutowareStateToBe(
          LegacyAutowareState::waiting_for_engage, LegacyAutowareState::driving);
        time_limit = std::decay_t<decltype(time_limit)>::max();
        break;
      case LegacyAutowareState::driving:
        break;
    }
  });
}

auto FieldOperatorApplication::engageable() const -> bool
{
  task_queue.rethrow();
  return task_queue.empty() and
         getLegacyAutowareState().value == LegacyAutowareState::waiting_for_engage;
}

auto FieldOperatorApplication::engaged() const -> bool
{
  task_queue.rethrow();
  return task_queue.empty() and getLegacyAutowareState().value == LegacyAutowareState::driving;
}

auto FieldOperatorApplication::planningStarted() const -> bool
{
  task_queue.rethrow();
  // Do not wait for the task queue: plan() may still be waiting for engagement readiness.
  // Accept later driving states as well, since PLANNING can be shorter than one frame.
  switch (getLegacyAutowareState().value) {
    case LegacyAutowareState::planning:
    case LegacyAutowareState::waiting_for_engage:
    case LegacyAutowareState::driving:
      return true;
    default:
      return false;
  }
}

auto FieldOperatorApplication::initialize(const geometry_msgs::msg::Pose & initial_pose) -> void
{
  if (not std::exchange(initialized, true)) {
    task_queue.delay([this, initial_pose]() {
      loadMrmBehaviorNames();
      switch (const auto state = getLegacyAutowareState(); state.value) {
        default:
          throw common::AutowareError(
            "The simulator attempted to initialize Autoware, but aborted because Autoware's "
            "current state is ",
            state, ".");
        case LegacyAutowareState::undefined:
          waitForAutowareStateToBe(
            LegacyAutowareState::undefined, LegacyAutowareState::initializing);
          [[fallthrough]];
        case LegacyAutowareState::initializing:
        case LegacyAutowareState::waiting_for_route:
          requestInitialPose(
            [&]() {
              auto request =
                std::make_shared<autoware_adapi_v1_msgs::srv::InitializeLocalization::Request>();
              request->pose.push_back([&]() {
                auto initial_pose_stamped = geometry_msgs::msg::PoseWithCovarianceStamped();
                initial_pose_stamped.header.stamp = get_clock()->now();
                initial_pose_stamped.header.frame_id = "map";
                initial_pose_stamped.pose.pose = initial_pose;
                return initial_pose_stamped;
              }());
              return request;
            }(),
            30);
          waitForAutowareStateToBe(
            LegacyAutowareState::initializing, LegacyAutowareState::waiting_for_route);
          EgoStartService();
          break;
      }
    });
  }
}

auto FieldOperatorApplication::loadMrmBehaviorNames() -> void
{
  if (mrm_behavior_name_source == "legacy") {
    return;
  } else if (mrm_behavior_name_source != "description") {
    throw common::Error(
      "Unexpected mrm_behavior_name_source: ", std::quoted(mrm_behavior_name_source),
      ". It must be \"legacy\" or \"description\".");
  }
  const auto response =
    requestListMrmDescription(std::make_shared<ListMrmDescription::Request>(), 10);
  auto names = std::unordered_map<std::uint16_t, std::string>();
  for (const auto & description : response->descriptions) {
    names.emplace(description.behavior, description.name);
    RCLCPP_INFO_STREAM(
      get_logger(), "MRM behavior " << description.behavior << " is named "
                                    << std::quoted(description.name) << ".");
  }
  std::atomic_store(
    &mrm_behavior_names,
    std::make_shared<const std::unordered_map<std::uint16_t, std::string>>(std::move(names)));
}

void FieldOperatorApplication::EgoStartService()
{
    std::thread([logger = get_logger()]() {
        RCLCPP_INFO(logger, "waiting 10 sec for /system/mrm/reset");
        std::this_thread::sleep_for(std::chrono::seconds(10));

        // MRM Reset Service
        // /system/mrm/reset resets the diagnostic graph (and the redundancy switcher on a redundant
        // setup) through autoware_mrm_reset_manager.
        [&logger]() {
          constexpr int timeout_seconds = 30;

          // `ros2 service call` waits for the service forever, so bound it with `timeout`.
          const std::string command =
            "timeout " + std::to_string(timeout_seconds) +
            " ros2 service call /system/mrm/reset tier4_external_api_msgs/srv/ResetMrm '{}' 2>&1";

          std::string output;
          FILE * pipe = ::popen(command.c_str(), "r");
          if (pipe == nullptr) {
            RCLCPP_ERROR_STREAM(logger, "/system/mrm/reset: failed to run command: " << command);
            return;
          }
          std::array<char, 256> buffer{};
          while (std::fgets(buffer.data(), buffer.size(), pipe) != nullptr) {
            output += buffer.data();
          }
          const int status = ::pclose(pipe);

          if (status == -1 or not WIFEXITED(status)) {
            RCLCPP_ERROR_STREAM(logger, "/system/mrm/reset: command terminated abnormally\n" << output);
            return;
          }
          if (const int exit_code = WEXITSTATUS(status); exit_code == 124) {
            RCLCPP_ERROR_STREAM(
              logger, "/system/mrm/reset: no response within " << timeout_seconds
                                                                << " sec (service not available?)\n"
                                                                << output);
            return;
          } else if (exit_code != 0) {
            RCLCPP_ERROR_STREAM(
              logger,
              "/system/mrm/reset: command failed with exit code " << exit_code << "\n" << output);
            return;
          }

          // Response is printed as `...ResponseStatus(code=<N>, message='...')`.
          // See tier4_external_api_msgs/msg/ResponseStatus.msg (SUCCESS=1).
          if (std::smatch match;
              std::regex_search(output, match, std::regex(R"(code=(\d+))")) and match[1] == "1") {
            RCLCPP_INFO(logger, "/system/mrm/reset: succeeded");
          } else {
            RCLCPP_ERROR_STREAM(
              logger, "/system/mrm/reset: service returned non-success status\n" << output);
          }
        }();

        // Ml Planner Force Start Service
        const std::string ml_planner_start_cmd =
          "timeout -k 2 3 ros2 service call "
          "/planning/trajectory_generator/neural_network_based_planner/ml_planner_node/service/start "
          "std_srvs/srv/SetBool \"{data: true}\"";
        const int ml_ret = std::system(ml_planner_start_cmd.c_str());
        if (ml_ret != 0) {
          RCLCPP_WARN(logger, "ml_planner start service call failed or timed out (status %d)", ml_ret);
        }
      }).detach();
}


auto FieldOperatorApplication::plan(
  const std::vector<geometry_msgs::msg::PoseStamped> & route, const bool allow_goal_modification)
  -> void
{
  assert(not route.empty());

  std::vector<geometry_msgs::msg::Pose> waypoints;
  if (route.size() > 1) {
    std::transform(
      route.begin(), route.end() - 1, std::back_inserter(waypoints),
      [](const auto & stamped_pose) { return stamped_pose.pose; });
  }

  RouteOption route_option;
  if (DetectMember_allow_goal_modification<RouteOption>::value) {
    route_option.allow_goal_modification = allow_goal_modification;
  }

  plan(route.back().pose, waypoints, route_option);
}

template <
  typename Request, typename Waypoint,
  typename = std::enable_if_t<
    std::is_same_v<Request, autoware_adapi_v1_msgs::srv::SetRoutePoints::Request> ||
    std::is_same_v<Request, autoware_adapi_v1_msgs::srv::SetRoute::Request> > >
static auto make(
  const geometry_msgs::msg::Pose & goal, const std::vector<Waypoint> & waypoints,
  const FieldOperatorApplication::RouteOption & option) -> std::shared_ptr<Request>
{
  auto request = std::make_shared<Request>();

  request->header.frame_id = "map";
  request->goal = goal;

  if constexpr (std::is_same_v<Request, autoware_adapi_v1_msgs::srv::SetRoutePoints::Request>) {
    request->waypoints.assign(waypoints.begin(), waypoints.end());
  } else if constexpr (std::is_same_v<Request, autoware_adapi_v1_msgs::srv::SetRoute::Request>) {
    request->segments.assign(waypoints.begin(), waypoints.end());
  }

  /*
     NOTE: The autoware_adapi_v1_msgs::srv::SetRoutePoints::Request
     type was created on 2022/09/05 [1], and the
     autoware_adapi_v1_msgs::msg::Option type data member was added
     to the autoware_adapi_v1_msgs::srv::SetRoutePoints::Request type
     on 2023/04/12 [2]. Therefore, we cannot expect
     autoware_adapi_v1_msgs::srv::SetRoutePoints::Request to always
     have a data member `option`.

     [1] https://github.com/autowarefoundation/autoware_adapi_msgs/commit/805f8ebd3ca24564844df9889feeaf183101fbef
     [2] https://github.com/autowarefoundation/autoware_adapi_msgs/commit/cf310bd038673b6cbef3ae3b61dfe607212de419
  */
  if constexpr (
    DetectMember_option<Request>::value and
    DetectMember_allow_goal_modification<decltype(std::declval<Request>().option)>::value) {
    request->option.allow_goal_modification = option.allow_goal_modification;
  }

  return request;
}

auto FieldOperatorApplication::plan(
  const geometry_msgs::msg::Pose & goal, const std::vector<geometry_msgs::msg::Pose> & waypoints,
  const RouteOption & option) -> void
{
  task_queue.delay([this, goal, waypoints, option]() {
    switch (const auto state = getLegacyAutowareState(); state.value) {
      default:
        throw common::AutowareError(
          "The simulator attempted to send a goal to Autoware, but was aborted because Autoware's "
          "current state is ",
          state, ".");
      case LegacyAutowareState::initializing:
        // The initial pose has been sent but has not yet reached Autoware.
      case LegacyAutowareState::arrived_goal:
        waitForAutowareStateToBe(state, LegacyAutowareState::waiting_for_route);
        [[fallthrough]];
      case LegacyAutowareState::waiting_for_route:
        requestSetRoutePoints(make<SetRoutePoints::Request>(goal, waypoints, option), 30);
        waitForAutowareStateToBe(
          LegacyAutowareState::waiting_for_route, LegacyAutowareState::planning);
        waitForAutowareStateToBe(
          LegacyAutowareState::planning, LegacyAutowareState::waiting_for_engage);
        break;
    }
  });
}

auto FieldOperatorApplication::plan(
  const geometry_msgs::msg::Pose & goal,
  const std::vector<autoware_adapi_v1_msgs::msg::RouteSegment> & waypoints,
  const RouteOption & option) -> void
{
  task_queue.delay([this, goal, waypoints, option]() {
    switch (const auto state = getLegacyAutowareState(); state.value) {
      default:
        throw common::AutowareError(
          "The simulator attempted to send a goal to Autoware, but was aborted because Autoware's "
          "current state is ",
          state, ".");
      case LegacyAutowareState::initializing:
        // The initial pose has been sent but has not yet reached Autoware.
      case LegacyAutowareState::arrived_goal:
        waitForAutowareStateToBe(state, LegacyAutowareState::waiting_for_route);
        [[fallthrough]];
      case LegacyAutowareState::waiting_for_route:
        requestSetRoute(make<SetRoute::Request>(goal, waypoints, option), 30);
        waitForAutowareStateToBe(
          LegacyAutowareState::waiting_for_route, LegacyAutowareState::planning);
        waitForAutowareStateToBe(
          LegacyAutowareState::planning, LegacyAutowareState::waiting_for_engage);
        break;
    }
  });
}

auto FieldOperatorApplication::requestAutoModeForCooperation(
  const std::string & module_name, bool enable) -> void
{
  /*
     The implementation of this function will not work properly if the
     `rtc_auto_mode_manager` package is present.
  */
  if (not isPackageExists("rtc_auto_mode_manager")) {
    task_queue.delay([this, module_name, enable]() {
      auto request = std::make_shared<AutoModeWithModule::Request>();
      request->module.type = toModuleType<tier4_rtc_msgs::msg::Module>(module_name);
      request->enable = enable;
      /*
         We attempt to resend the service up to 30 times, but this number of
         times was determined by heuristics, not for any technical reason.
      */
      requestSetRtcAutoMode(request, 30);
    });
  } else {
    throw common::Error(
      "FieldOperatorApplication::requestAutoModeForCooperation is not supported in this "
      "environment, because rtc_auto_mode_manager is present.");
  }
}

auto FieldOperatorApplication::sendCooperateCommand(
  const std::string & module_name, const std::string & command) -> void
{
  const auto command_type = [&]() {
    if (command == "ACTIVATE") {
      return tier4_rtc_msgs::msg::Command::ACTIVATE;
    } else if (command == "DEACTIVATE") {
      return tier4_rtc_msgs::msg::Command::DEACTIVATE;
    } else {
      throw common::Error("Unexpected command for tier4_rtc_msgs::msg::Command: ", command, ".");
    }
  }();

  /*
     NOTE: Used cooperate statuses will be deleted correctly in Autoware side
     and provided via topic update. But, their update rate (typ. 10Hz) is lower
     than the one of scenario_simulator_v2. So, we need to check cooperate
     statuses if they are used or not in scenario_simulator_v2 side to avoid
     sending the same cooperate command when sending multiple commands between
     updates of cooperate statuses.
  */
  static std::vector<tier4_rtc_msgs::msg::CooperateStatus> used_cooperate_statuses;

  auto is_used_cooperate_status = [](const auto & cooperate_status) {
    return std::find_if(
             used_cooperate_statuses.begin(), used_cooperate_statuses.end(),
             [&cooperate_status](const auto & used_cooperate_status) {
               return used_cooperate_status.module == cooperate_status.module &&
                      used_cooperate_status.uuid == cooperate_status.uuid &&
                      used_cooperate_status.command_status.type ==
                        cooperate_status.command_status.type;
             }) != used_cooperate_statuses.end();
  };

  auto is_valid_cooperate_status =
    [](const auto & cooperate_status, auto command_type, auto module_type) {
      /**
         The finish_distance filter is set to over -20.0, because some valid rtc
         statuses has negative finish_distance due to the errors of localization or
         numerical calculation. This threshold is advised by a member of TIER IV
         planning and control team.

         The difference in the variable referred as a distance is the impact of the
         message specification changes in the following URL. This was also decided
         after consulting with a member of TIER IV planning and control team. ref:
         https://github.com/tier4/tier4_autoware_msgs/commit/8b85e6e43aa48cf4a439c77bf4bf6aee2e70c3ef
      */
      if constexpr (DetectMember_distance<tier4_rtc_msgs::msg::CooperateStatus>::value) {
        return cooperate_status.module.type == module_type &&
               command_type != cooperate_status.command_status.type &&
               cooperate_status.distance >= -20.0;
      } else {
        return cooperate_status.module.type == module_type &&
               command_type != cooperate_status.command_status.type &&
               cooperate_status.finish_distance >= -20.0;
      }
    };

  const auto cooperate_status_array = getCooperateStatusArray();

  if (const auto cooperate_status = std::find_if(
        cooperate_status_array.statuses.begin(), cooperate_status_array.statuses.end(),
        [&, module_type = toModuleType<tier4_rtc_msgs::msg::Module>(module_name)](
          const auto & cooperate_status) {
          return is_valid_cooperate_status(cooperate_status, command_type, module_type) &&
                 not is_used_cooperate_status(cooperate_status);
        });
      cooperate_status == cooperate_status_array.statuses.end()) {
    std::stringstream what;
    what
      << "Failed to send a cooperate command: Cannot find a valid request to cooperate for module "
      << std::quoted(module_name) << " and command " << std::quoted(command) << ". "
      << "Please check if the situation is such that the request occurs when sending.";
    throw common::Error(what.str());
  } else {
    tier4_rtc_msgs::msg::CooperateCommand cooperate_command;
    cooperate_command.module = cooperate_status->module;
    cooperate_command.uuid = cooperate_status->uuid;
    cooperate_command.command.type = command_type;

    auto request = std::make_shared<tier4_rtc_msgs::srv::CooperateCommands::Request>();
    request->stamp = cooperate_status_array.stamp;
    request->commands.push_back(cooperate_command);

    task_queue.delay([this, request]() { requestCooperateCommands(request, 30); });

    used_cooperate_statuses.push_back(*cooperate_status);
  }
}

auto FieldOperatorApplication::setVelocityLimit(double velocity_limit) -> void
{
  task_queue.delay([this, velocity_limit]() {
    auto request = std::make_shared<SetVelocityLimit::Request>();
    request->velocity = velocity_limit;
    /*
       We attempt to resend the service up to 30 times, but this number of
       times was determined by heuristics, not for any technical reason.
    */
    requestSetVelocityLimit(request, 30);
  });
}

auto FieldOperatorApplication::getLegacyAutowareState() const -> LegacyAutowareState
{
#if __has_include(<autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>) and \
    __has_include(<autoware_adapi_v1_msgs/msg/route_state.hpp>) and \
    __has_include(<autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>)
  return LegacyAutowareState(
    getLocalizationState(), getRouteState(), getOperationModeState(), now());
#else
  return LegacyAutowareState(getAutowareState());
#endif
}

auto FieldOperatorApplication::spinSome() -> void
{
  task_queue.rethrow();

  if (rclcpp::ok()) {
    if (process_id) {
      auto status = 0;
      if (const auto id = waitpid(process_id, &status, WNOHANG); id < 0) {
        switch (errno) {
          case ECHILD:
            process_id = 0;
            throw common::AutowareError("Autoware process is already terminated");
          default:
            RCLCPP_ERROR_STREAM(
              get_logger(), std::system_error(errno, std::system_category()).what());
            std::exit(EXIT_FAILURE);
        }
      } else if (0 < id) {
        if (WIFEXITED(status)) {
          process_id = 0;
          throw common::AutowareError(
            "Autoware process is unintentionally exited. exit code: ", WEXITSTATUS(status));
        } else if (WIFSIGNALED(status)) {
          process_id = 0;
          throw common::AutowareError("Autoware process is killed. signal is ", WTERMSIG(status));
        }
      }
    }

    executor.spin_some();
  }
}
}  // namespace concealer
