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

#ifndef GEOMETRY__QUATERNION__QUATERNION_TO_EULER_HPP_
#define GEOMETRY__QUATERNION__QUATERNION_TO_EULER_HPP_

#include <boost/math/constants/constants.hpp>
#include <cmath>
#include <geometry/quaternion/is_like_quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace math
{
namespace geometry
{
template <
  typename T, std::enable_if_t<std::conjunction_v<IsLikeQuaternion<T>>, std::nullptr_t> = nullptr>
auto convertQuaternionToEulerAngle(const T & q)
{
  // The elements of the rotation matrix of q, in the same order of operations as tf2::Matrix3x3.
  const auto s = 2.0 / (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  const auto m00 = 1.0 - (q.y * (q.y * s) + q.z * (q.z * s));
  const auto m10 = q.x * (q.y * s) + q.w * (q.z * s);
  const auto m20 = q.x * (q.z * s) - q.w * (q.y * s);
  const auto m21 = q.y * (q.z * s) + q.w * (q.x * s);
  const auto m22 = 1.0 - (q.x * (q.x * s) + q.y * (q.y * s));

  if (std::abs(m20) >= 1) {
    // Gimbal lock: only the sum or difference of roll and yaw is determined, so yaw is set to zero.
    return geometry_msgs::build<geometry_msgs::msg::Vector3>()
      .x(std::atan2(m21, m22))
      .y(std::copysign(boost::math::constants::half_pi<double>(), -m20))
      .z(0.0);
  } else {
    const auto pitch = -std::asin(m20);
    return geometry_msgs::build<geometry_msgs::msg::Vector3>()
      .x(std::atan2(m21 / std::cos(pitch), m22 / std::cos(pitch)))
      .y(pitch)
      .z(std::atan2(m10 / std::cos(pitch), m00 / std::cos(pitch)));
  }
}
}  // namespace geometry
}  // namespace math

#endif  // GEOMETRY__QUATERNION__QUATERNION_TO_EULER_HPP_
