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

#ifndef CONCEALER__FIELD_OPERATOR_APPLICATION_ENGINE_HPP_
#define CONCEALER__FIELD_OPERATOR_APPLICATION_ENGINE_HPP_

#include <concealer/field_operator_application.hpp>
#include <concealer/launch.hpp>
#include <cstdint>
#include <get_parameter/get_parameter.hpp>
#include <iomanip>
#include <scenario_simulator_exception/exception.hpp>
#include <string>
#include <vector>

namespace concealer
{
/*
   WARNING: THIS IS A TRANSITIONAL ADAPTER. DO NOT USE IT IN NEW CODE.

   This class is not a part of the interface that concealer is meant to
   provide. It only holds the code that traffic_simulator's EgoEntity needs in
   order to use FieldOperatorApplication, so that traffic_simulator itself
   does not have to depend on concealer. It will be removed when EgoEntity no
   longer needs it.
*/
struct FieldOperatorApplicationEngine : public FieldOperatorApplication
{
  template <typename Configuration>
  explicit FieldOperatorApplicationEngine(
    const Configuration & configuration,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_parameters)
  : FieldOperatorApplication([&]() {
      if (const auto architecture_type = common::getParameter<std::string>(
            node_parameters, "architecture_type", "awf/universe/20240605");
          architecture_type.find("awf/universe") != std::string::npos) {
        auto parameters =
          common::getParameter<std::vector<std::string>>(node_parameters, "autoware.", {});
        std::string vehicle_id;

        try {
          vehicle_id = common::getParameter<std::string>(node_parameters, "vehicle_id");
        } catch (...) {
          vehicle_id = std::to_string(common::getParameter<int>(node_parameters, "vehicle_id"));
        }
        if (vehicle_id != "default" && !vehicle_id.empty()) {
          parameters.push_back("vehicle_id:=" + vehicle_id);
        }
        // clang-format off
        parameters.push_back("map_path:=" + configuration.map_path.string());
        parameters.push_back("lanelet2_map_file:=" + configuration.getLanelet2MapFile());
        parameters.push_back("pointcloud_map_file:=" + configuration.getPointCloudMapFile());
        parameters.push_back("sensor_model:=" + common::getParameter<std::string>(node_parameters, "sensor_model"));
        parameters.push_back("vehicle_model:=" + common::getParameter<std::string>(node_parameters, "vehicle_model"));
        parameters.push_back("rviz_config:=" + common::getParameter<std::string>(node_parameters, "rviz_config"));
        parameters.push_back("scenario_simulation:=true");
        parameters.push_back("use_foa:=false");
        parameters.push_back("perception/enable_traffic_light:=" + std::string(architecture_type >= "awf/universe/20230906" ? "true" : "false"));
        parameters.push_back("use_sim_time:=" + std::string(common::getParameter<bool>(node_parameters, "use_sim_time", false) ? "true" : "false"));
        parameters.push_back("localization_sim_mode:=" + std::string(common::getParameter<bool>(node_parameters, "simulate_localization") ? "api" : "pose_twist_estimator"));
        // clang-format on

        return common::getParameter<bool>(node_parameters, "launch_autoware", true)
                 ? ros2_launch(
                     common::getParameter<std::string>(node_parameters, "autoware_launch_package"),
                     common::getParameter<std::string>(node_parameters, "autoware_launch_file"),
                     parameters)
                 : 0;
      } else {
        throw common::SemanticError(
          "Unexpected architecture_type ", std::quoted(architecture_type), " was given.");
      }
    }())
  {
  }

  auto getRouteLanelets() const -> std::vector<std::int64_t>
  {
    return concealer::getRouteLanelets(getRoute());
  }

  auto getTurnIndicatorsCommandName() const -> std::string
  {
    switch (getTurnIndicatorsCommand().command) {
      case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE:
        return "DISABLE";
      case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_LEFT:
        return "ENABLE_LEFT";
      case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_RIGHT:
        return "ENABLE_RIGHT";
      case autoware_vehicle_msgs::msg::TurnIndicatorsCommand::NO_COMMAND:
        return "NO_COMMAND";
      default:
        return "";
    }
  }

  auto plan(
    const geometry_msgs::msg::Pose & goal, const std::vector<std::int64_t> & route,
    const bool allow_goal_modification) -> void
  {
    RouteOption route_option;
    route_option.allow_goal_modification = allow_goal_modification;

    std::vector<autoware_adapi_v1_msgs::msg::RouteSegment> route_segments;
    for (const auto id : route) {
      autoware_adapi_v1_msgs::msg::RouteSegment segment;
      segment.preferred.id = id;
      segment.preferred.type = "lane";
      // NOTE: If traffic_simulator supports to the overlap of lanelet pose,
      //       the second and subsequent lanelet pose are packed into segment.alternatives.
      route_segments.push_back(segment);
    }

    FieldOperatorApplication::plan(goal, route_segments, route_option);
  }

  auto plan(
    const geometry_msgs::msg::Pose & goal, const std::vector<geometry_msgs::msg::Pose> & waypoints,
    const bool allow_goal_modification) -> void
  {
    RouteOption route_option;
    route_option.allow_goal_modification = allow_goal_modification;

    FieldOperatorApplication::plan(goal, waypoints, route_option);
  }
};
}  // namespace concealer

#endif  // CONCEALER__FIELD_OPERATOR_APPLICATION_ENGINE_HPP_
