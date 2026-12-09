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

#ifndef GEOMETRY__BOOST__QVM_HPP_
#define GEOMETRY__BOOST__QVM_HPP_

#include <boost/qvm/deduce_vec.hpp>
#include <boost/qvm/mat.hpp>
#include <boost/qvm/quat_traits.hpp>
#include <boost/qvm/vec_traits.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <tuple>

namespace boost::qvm
{
template <>
struct vec_traits<geometry_msgs::msg::Point>
{
  static const int dim = 3;

  using scalar_type = double;

  template <int I>
  static auto write_element(geometry_msgs::msg::Point & v) -> scalar_type &
  {
    return std::get<I>(std::tie(v.x, v.y, v.z));
  }

  template <int I>
  static auto read_element(const geometry_msgs::msg::Point & v) -> scalar_type
  {
    return std::get<I>(std::tie(v.x, v.y, v.z));
  }
};

template <>
struct vec_traits<geometry_msgs::msg::Vector3>
{
  static const int dim = 3;

  using scalar_type = double;

  template <int I>
  static auto write_element(geometry_msgs::msg::Vector3 & v) -> scalar_type &
  {
    return std::get<I>(std::tie(v.x, v.y, v.z));
  }

  template <int I>
  static auto read_element(const geometry_msgs::msg::Vector3 & v) -> scalar_type
  {
    return std::get<I>(std::tie(v.x, v.y, v.z));
  }
};

template <>
struct quat_traits<geometry_msgs::msg::Quaternion>
{
  using scalar_type = double;

  template <int I>
  static auto write_element(geometry_msgs::msg::Quaternion & q) -> scalar_type &
  {
    return std::get<I>(std::tie(q.w, q.x, q.y, q.z));
  }

  template <int I>
  static auto read_element(const geometry_msgs::msg::Quaternion & q) -> scalar_type
  {
    return std::get<I>(std::tie(q.w, q.x, q.y, q.z));
  }
};

template <>
struct deduce_vec2<geometry_msgs::msg::Point, geometry_msgs::msg::Vector3, 3>
{
  using type = geometry_msgs::msg::Point;
};

template <>
struct deduce_vec2<mat<double, 3, 3>, geometry_msgs::msg::Point, 3>
{
  using type = geometry_msgs::msg::Point;
};

template <>
struct deduce_vec2<geometry_msgs::msg::Vector3, geometry_msgs::msg::Point, 3>
{
  using type = geometry_msgs::msg::Vector3;
};

template <>
struct deduce_vec2<geometry_msgs::msg::Quaternion, geometry_msgs::msg::Point, 3>
{
  using type = geometry_msgs::msg::Point;
};

template <>
struct deduce_vec2<geometry_msgs::msg::Quaternion, geometry_msgs::msg::Vector3, 3>
{
  using type = geometry_msgs::msg::Vector3;
};
}  // namespace boost::qvm

#endif  // GEOMETRY__BOOST__QVM_HPP_
