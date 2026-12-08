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

#include <geometry/quaternion/get_rotation.hpp>
#include <geometry/quaternion/get_rotation_matrix.hpp>
#include <geometry/transform.hpp>

namespace math
{
namespace geometry
{
namespace
{
auto transformPointWithMatrix(
  const Eigen::Matrix3d & rotation, const geometry_msgs::msg::Point & translation,
  const geometry_msgs::msg::Point & point) -> geometry_msgs::msg::Point
{
  const Eigen::Vector3d transformed_vector =
    rotation * Eigen::Vector3d(point.x, point.y, point.z);
  geometry_msgs::msg::Point transformed;
  transformed.x = transformed_vector.x() + translation.x;
  transformed.y = transformed_vector.y() + translation.y;
  transformed.z = transformed_vector.z() + translation.z;
  return transformed;
}
}  // namespace

std::vector<geometry_msgs::msg::Point> transformPoints(
  const geometry_msgs::msg::Pose & pose, const std::vector<geometry_msgs::msg::Point> & points)
{
  std::vector<geometry_msgs::msg::Point> ret;
  ret.reserve(points.size());
  const auto rotation = math::geometry::getRotationMatrix(pose.orientation);
  std::transform(
    points.begin(), points.end(), std::back_inserter(ret),
    [&rotation, &pose](const geometry_msgs::msg::Point & point) {
      return transformPointWithMatrix(rotation, pose.position, point);
    });
  return ret;
}

std::vector<geometry_msgs::msg::Point> transformPoints(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & sensor_pose,
  const std::vector<geometry_msgs::msg::Point> & points)
{
  std::vector<geometry_msgs::msg::Point> ret;
  ret.reserve(points.size());
  const auto rotation = math::geometry::getRotationMatrix(
    math::geometry::getRotation(sensor_pose.orientation, pose.orientation));
  auto translation = pose.position;
  translation.x -= sensor_pose.position.x;
  translation.y -= sensor_pose.position.y;
  translation.z -= sensor_pose.position.z;
  std::transform(
    points.begin(), points.end(), std::back_inserter(ret),
    [&rotation, &translation](const geometry_msgs::msg::Point & point) {
      return transformPointWithMatrix(rotation, translation, point);
    });
  return ret;
}
}  // namespace geometry
}  // namespace math
