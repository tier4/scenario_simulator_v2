// Copyright 2026 TIER IV, Inc.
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

// Nodes for the Autoware components the runner calls as functions (map_based_prediction's predictors,
// the MPC and PID controllers, control_validator), whichever API the underlay has.
//
// A later Autoware takes autoware::agnocast_wrapper::Node where an earlier one takes rclcpp::Node (and the
// wrapper's own diagnostic Updater). In a build without Agnocast the wrapper owns an rclcpp::Node, which it
// makes itself, so it cannot be put around a node made here. make_node therefore makes the wrapper and
// hands out its rclcpp::Node, aliasing the wrapper's lifetime: everything that takes an rclcpp::Node (the
// parameters, the clock the runner overrides, the intra-process tap, the publishers) is the same node as
// before, and wrapper_of() gives the wrapper of such a node to the components that want it.
// Which API the underlay has is read from its headers by CMakeLists.txt (LR_*_WRAPPER_NODE); nothing here
// knows a workspace's name, and with neither definition this file is rclcpp::Node as it always was.

#ifndef LOCKSTEP_RUNNER__ROS_COMPAT_HPP_
#define LOCKSTEP_RUNNER__ROS_COMPAT_HPP_

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#if defined(LR_MBP_WRAPPER_NODE) || defined(LR_CTRL_WRAPPER_NODE) || defined(LR_CV_WRAPPER_NODE) || \
  defined(LR_PLANNING_WRAPPER_NODE)
#define LR_ANY_WRAPPER_NODE 1
#include <autoware/agnocast_wrapper/autoware_agnocast_wrapper.hpp>
#include <autoware/agnocast_wrapper/diagnostic_updater.hpp>
#include <autoware/agnocast_wrapper/node.hpp>
#include <autoware/agnocast_wrapper/runtime.hpp>
#else
#include <diagnostic_updater/diagnostic_updater.hpp>
#endif

namespace lockstep_runner::compat
{
#ifdef LR_ANY_WRAPPER_NODE
using WrapperNode = autoware::agnocast_wrapper::Node;
using WrapperUpdater = autoware::agnocast_wrapper::diagnostic_updater::Updater;

namespace detail
{
struct Registry
{
  std::mutex mutex;
  std::unordered_map<const rclcpp::Node *, std::weak_ptr<WrapperNode>> wrappers;
};

inline Registry & registry()
{
  static Registry r;
  return r;
}
}  // namespace detail

// The rclcpp::Node of a new wrapper node; the wrapper lives as long as the returned pointer (or a copy).
inline rclcpp::Node::SharedPtr make_node(const std::string & name, const rclcpp::NodeOptions & options)
{
  // The wrapper of a workspace built with ENABLE_AGNOCAST=1 picks its backend from ENABLE_AGNOCAST at run
  // time; only the rclcpp one hands out an rclcpp::Node (psim's in_image.sh runs with ENABLE_AGNOCAST=0).
  if (autoware::agnocast_wrapper::use_agnocast()) {
    throw std::runtime_error(
      "lockstep_runner needs the rclcpp backend of autoware_agnocast_wrapper: run it with ENABLE_AGNOCAST=0");
  }
  auto wrapper = std::make_shared<WrapperNode>(name, options);
  const std::shared_ptr<rclcpp::Node> inner = wrapper->get_rclcpp_node();
  rclcpp::Node::SharedPtr node(wrapper, inner.get());
  auto & r = detail::registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  r.wrappers[inner.get()] = wrapper;
  return node;
}

// The wrapper of a node made by make_node (std::logic_error for any other node).
inline WrapperNode & wrapper_of(rclcpp::Node & node)
{
  auto & r = detail::registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  const auto it = r.wrappers.find(&node);
  const auto wrapper = it == r.wrappers.end() ? nullptr : it->second.lock();
  if (!wrapper) {
    throw std::logic_error(std::string("node ") + node.get_name() + " was not made by lockstep_runner::compat::make_node");
  }
  return *wrapper;
}
#else
inline rclcpp::Node::SharedPtr make_node(const std::string & name, const rclcpp::NodeOptions & options)
{
  return std::make_shared<rclcpp::Node>(name, options);
}
#endif

// The rclcpp::Node of a component the factory made (rclcpp_components::NodeInstanceWrapper::get_node_instance()):
// the component derives from agnocast_wrapper::Node where the underlay's nodes do, from rclcpp::Node otherwise.
inline rclcpp::Node::SharedPtr component_node(const std::shared_ptr<void> & instance)
{
#ifdef LR_MBP_WRAPPER_NODE
  const auto wrapper = std::static_pointer_cast<WrapperNode>(instance);
  return rclcpp::Node::SharedPtr(wrapper, wrapper->get_rclcpp_node().get());
#else
  return std::static_pointer_cast<rclcpp::Node>(instance);
#endif
}

// A read-only shared message as the underlay's callbacks and data take it: autoware_agnocast_wrapper's
// message_ptr where the workspace was built with ENABLE_AGNOCAST=1 (AUTOWARE_MESSAGE_CONST_SHARED_PTR), else
// the std::shared_ptr it always was.
#ifdef LR_ANY_WRAPPER_NODE
template <typename T>
AUTOWARE_MESSAGE_CONST_SHARED_PTR(T) const_message(std::shared_ptr<const T> message)
{
  return AUTOWARE_MESSAGE_CONST_SHARED_PTR(T)(std::move(message));
}
#else
template <typename T>
std::shared_ptr<const T> const_message(std::shared_ptr<const T> message)
{
  return message;
}
#endif

// What the component's constructor takes in its place of an rclcpp::Node.
#ifdef LR_MBP_WRAPPER_NODE
inline WrapperNode & for_prediction(rclcpp::Node & node) { return wrapper_of(node); }
inline WrapperNode * for_prediction(rclcpp::Node * node) { return &wrapper_of(*node); }
#else
inline rclcpp::Node & for_prediction(rclcpp::Node & node) { return node; }
inline rclcpp::Node * for_prediction(rclcpp::Node * node) { return node; }
#endif

#ifdef LR_CTRL_WRAPPER_NODE
inline WrapperNode & for_control(rclcpp::Node & node) { return wrapper_of(node); }
inline std::shared_ptr<WrapperUpdater> make_updater(rclcpp::Node & node)
{
  return std::make_shared<WrapperUpdater>(&wrapper_of(node));
}
#else
inline rclcpp::Node & for_control(rclcpp::Node & node) { return node; }
inline std::shared_ptr<::diagnostic_updater::Updater> make_updater(rclcpp::Node & node)
{
  return std::make_shared<::diagnostic_updater::Updater>(&node);
}
#endif

#ifdef LR_PLANNING_WRAPPER_NODE
inline WrapperNode & for_planning(rclcpp::Node & node) { return wrapper_of(node); }
#else
inline rclcpp::Node & for_planning(rclcpp::Node & node) { return node; }
#endif

#ifdef LR_CV_WRAPPER_NODE
inline WrapperNode & for_control_validator(rclcpp::Node & node) { return wrapper_of(node); }
#else
inline rclcpp::Node & for_control_validator(rclcpp::Node & node) { return node; }
#endif
}  // namespace lockstep_runner::compat

#endif  // LOCKSTEP_RUNNER__ROS_COMPAT_HPP_
