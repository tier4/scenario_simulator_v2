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

// Feeds the recorded objects (and traffic signals) of a window to map_based_prediction, either the
// runner's lockstep_runner::Prediction (--impl rebuilt) or the real MapBasedPredictionNode made
// through its component factory (--impl node: callbacks called with handle_message, output read back
// with a subscription's take(), signals published to its /traffic_signals polling subscription), and
// writes every output so that two runs can be compared with cmp. One implementation per process.
//
// The calls follow the runner: on the frame grid k * frame_ns, first the signals up to t
// (RecordedTrafficSignals::take_up_to), then the objects at t (RecordedObjects::at) when they are new,
// restamped with epoch + t, at ROS time epoch + t.
//
//   lockstep_runner_prediction_check --impl rebuilt|node --bag <bag> --start <s> --end <s>
//     --map-bag <mcap with /map/vector_map> | --map-bin <CDR file> --params <map_based_prediction.param.yaml>
//     [--frame-ns N] [--no-signals] [--param name:=value]... [--out <binary>] [--params-out <text>]
//
// stdout: one line per call (t, objects in/out, labels, paths). --out: each output serialized (CDR),
// preceded by its length (uint64). --params-out: the declared parameters, sorted, values in %.17g.
// stderr: timings.

#include "lockstep_runner/prediction.hpp"
#include "lockstep_runner/ros_compat.hpp"
#include "lockstep_runner/seams.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>

#include <rcl/time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware_map_msgs::msg::LaneletMapBin;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_perception_msgs::msg::TrafficLightGroupArray;
using lockstep_runner::Nanoseconds;

struct Options
{
  std::string impl, bag, map_bag, map_bin, params, out, params_out;
  double start = 0.0, end = 40.0;
  Nanoseconds frame_ns = 33'333'333;
  bool signals = true;
  std::vector<std::string> overrides;  // name:=value
};

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") break;
    if (arg == "--no-signals") {
      o.signals = false;
      continue;
    }
    if (i + 1 >= argc) throw std::runtime_error("no value for " + arg);
    const std::string value = argv[++i];
    if (arg == "--impl") o.impl = value;
    else if (arg == "--bag") o.bag = value;
    else if (arg == "--map-bag") o.map_bag = value;
    else if (arg == "--map-bin") o.map_bin = value;
    else if (arg == "--params") o.params = value;
    else if (arg == "--out") o.out = value;
    else if (arg == "--params-out") o.params_out = value;
    else if (arg == "--start") o.start = std::stod(value);
    else if (arg == "--end") o.end = std::stod(value);
    else if (arg == "--frame-ns") o.frame_ns = std::stoll(value);
    else if (arg == "--param") o.overrides.push_back(value);
    else throw std::runtime_error("unknown option " + arg);
  }
  if ((o.impl != "rebuilt" && o.impl != "node") || o.bag.empty() || (o.map_bag.empty() && o.map_bin.empty()) || o.params.empty()) {
    throw std::runtime_error("--impl rebuilt|node, --bag, --map-bag (or --map-bin) and --params are required");
  }
  return o;
}

LaneletMapBin read_map(const std::string & path)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = path;
  if (path.size() > 5 && path.substr(path.size() - 5) == ".mcap") storage.storage_id = "mcap";
  rosbag2_cpp::Reader reader;
  reader.open(storage);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {"/map/vector_map"};
  reader.set_filter(filter);
  if (!reader.has_next()) throw std::runtime_error("no /map/vector_map in " + path);
  const auto message = reader.read_next();
  rclcpp::SerializedMessage serialized(*message->serialized_data);
  LaneletMapBin map;
  rclcpp::Serialization<LaneletMapBin>().deserialize_message(&serialized, &map);
  return map;
}

// A LaneletMapBin as CDR in a file (lockstep_runner_map_check --out-bin).
LaneletMapBin read_map_bin(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  const std::vector<char> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (bytes.empty()) throw std::runtime_error("no map bin in " + path);
  rclcpp::SerializedMessage serialized(bytes.size());
  auto & raw = serialized.get_rcl_serialized_message();
  std::copy(bytes.begin(), bytes.end(), reinterpret_cast<char *>(raw.buffer));
  raw.buffer_length = bytes.size();
  LaneletMapBin map;
  rclcpp::Serialization<LaneletMapBin>().deserialize_message(&serialized, &map);
  return map;
}

// "name:=value" as a parameter override (bool, integer, double or string, as YAML would read it).
rclcpp::Parameter parse_override(const std::string & text)
{
  const auto at = text.find(":=");
  if (at == std::string::npos) throw std::runtime_error("--param takes name:=value, not " + text);
  const auto name = text.substr(0, at);
  const auto value = text.substr(at + 2);
  if (value == "true" || value == "false") return rclcpp::Parameter(name, value == "true");
  try {
    size_t used = 0;
    const auto integer = std::stoll(value, &used);
    if (used == value.size()) return rclcpp::Parameter(name, static_cast<int64_t>(integer));
    const auto real = std::stod(value, &used);
    if (used == value.size()) return rclcpp::Parameter(name, real);
  } catch (const std::exception &) {
  }
  return rclcpp::Parameter(name, value);
}

rclcpp::NodeOptions node_options(const Options & o)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", o.params});
  for (const auto & text : o.overrides) options.parameter_overrides().push_back(parse_override(text));
  return options;
}

std::string format(const rclcpp::ParameterValue & value)
{
  char buffer[64];
  const auto real = [&](double x) {
    std::snprintf(buffer, sizeof buffer, "%.17g", x);
    return std::string(buffer);
  };
  std::ostringstream out;
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL: out << (value.get<bool>() ? "true" : "false"); break;
    case rclcpp::ParameterType::PARAMETER_INTEGER: out << value.get<int64_t>(); break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE: out << real(value.get<double>()); break;
    case rclcpp::ParameterType::PARAMETER_STRING: out << '"' << value.get<std::string>() << '"'; break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: {
      out << '[';
      const auto v = value.get<std::vector<double>>();
      for (size_t i = 0; i < v.size(); ++i) out << (i ? ", " : "") << real(v[i]);
      out << ']';
      break;
    }
    default: out << rclcpp::to_string(value);
  }
  return out.str();
}

// The declared parameters, without the ones every node has.
void write_params(rclcpp::Node & node, const std::string & path)
{
  auto names = node.list_parameters({}, 0).names;
  std::sort(names.begin(), names.end());
  std::ofstream out(path);
  for (const auto & name : names) {
    if (name == "use_sim_time" || name.rfind("qos_overrides.", 0) == 0) continue;
    out << name << " = " << format(node.get_parameter(name).get_parameter_value()) << '\n';
  }
}

void set_time(rclcpp::Node & node, Nanoseconds t)
{
  if (rcl_set_ros_time_override(node.get_clock()->get_clock_handle(), t) != RCL_RET_OK) {
    throw std::runtime_error("failed to set the clock");
  }
}

builtin_interfaces::msg::Time to_stamp(Nanoseconds t)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(t / 1'000'000'000);
  stamp.nanosec = static_cast<uint32_t>(t % 1'000'000'000);
  return stamp;
}

// Hands a message to a node's subscription callback as an executor would, without one (smoke.cpp).
template <typename Message>
void dispatch(rclcpp::Node & node, const std::string & topic, const Message & message)
{
  rclcpp::SubscriptionBase::SharedPtr found;
  node.get_node_base_interface()->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
    group->find_subscription_ptrs_if([&](const rclcpp::SubscriptionBase::SharedPtr & subscription) {
      if (subscription->get_topic_name() == topic) found = subscription;
      return false;
    });
  });
  if (!found) throw std::runtime_error(std::string(node.get_fully_qualified_name()) + " has no subscription on " + topic);
  std::shared_ptr<void> erased = std::make_shared<Message>(message);
  found->handle_message(erased, rclcpp::MessageInfo{});
}

// Either implementation behind one call.
class Predictor
{
public:
  virtual ~Predictor() = default;
  virtual PredictedObjects predict(
    const TrackedObjects & objects, const TrafficLightGroupArray * latest_signal, Nanoseconds ros_time) = 0;
  // Called with every signal message as it arrives (the node needs each published).
  virtual void signal_arrived(const TrafficLightGroupArray &) {}
};

class Rebuilt : public Predictor
{
public:
  Rebuilt(const Options & o, const LaneletMapBin & map)
  : node_(lockstep_runner::compat::make_node("map_based_prediction", node_options(o))),
    prediction_(*node_, map)
  {
    if (!o.params_out.empty()) write_params(*node_, o.params_out);
  }
  PredictedObjects predict(
    const TrackedObjects & objects, const TrafficLightGroupArray * latest_signal, Nanoseconds ros_time) override
  {
    return prediction_.predict(objects, latest_signal, ros_time);
  }

private:
  rclcpp::Node::SharedPtr node_;
  lockstep_runner::Prediction prediction_;
};

class RealNode : public Predictor
{
public:
  RealNode(const Options & o, const LaneletMapBin & map)
  {
    std::string content, prefix;
    if (!ament_index_cpp::get_resource("rclcpp_components", "autoware_map_based_prediction", content, &prefix)) {
      throw std::runtime_error("no rclcpp_components resource for autoware_map_based_prediction");
    }
    const auto separator = content.find(';');
    const std::string class_name = content.substr(0, separator);
    std::string library = content.substr(separator + 1);
    library = library.substr(0, library.find('\n'));
    library = ament_index_cpp::get_package_prefix("autoware_map_based_prediction") + "/" + library;
    loader_ = std::make_unique<class_loader::ClassLoader>(library);
    auto factory = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<" + class_name + ">");
    wrapper_ = std::make_unique<rclcpp_components::NodeInstanceWrapper>(factory->create_node_instance(node_options(o)));
    node_ = lockstep_runner::compat::component_node(wrapper_->get_node_instance());
    if (rcl_enable_ros_time_override(node_->get_clock()->get_clock_handle()) != RCL_RET_OK) {
      throw std::runtime_error("failed to override the clock of the node");
    }
    if (!o.params_out.empty()) write_params(*node_, o.params_out);
    dispatch(*node_, "/vector_map", map);
    peer_ = std::make_shared<rclcpp::Node>("prediction_check_peer");
    signals_ = peer_->create_publisher<TrafficLightGroupArray>("/traffic_signals", rclcpp::QoS{1});
    output_ = peer_->create_subscription<PredictedObjects>(
      "/map_based_prediction/output/objects", rclcpp::QoS{1}, [](PredictedObjects::ConstSharedPtr) {});
  }
  void signal_arrived(const TrafficLightGroupArray & message) override { signals_->publish(message); }
  PredictedObjects predict(const TrackedObjects & objects, const TrafficLightGroupArray *, Nanoseconds ros_time) override
  {
    set_time(*node_, ros_time);
    dispatch(*node_, "/map_based_prediction/input/objects", objects);
    PredictedObjects predicted;
    rclcpp::MessageInfo info;
    // The node publishes on its own publisher and this peer reads it through the middleware: the message is
    // normally there at once, but not always (a node that makes its output through the agnocast wrapper's
    // publisher sometimes needs a few ms), so wait for it rather than call it a failure at the first miss.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!output_->take(predicted, info)) {
      if (std::chrono::steady_clock::now() > deadline) {
        throw std::runtime_error("the node's output was not read back by take() within 5 s");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    PredictedObjects extra;
    if (output_->take(extra, info)) throw std::runtime_error("more than one output for one input");
    return predicted;
  }

private:
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::unique_ptr<rclcpp_components::NodeInstanceWrapper> wrapper_;
  rclcpp::Node::SharedPtr node_, peer_;
  rclcpp::Publisher<TrafficLightGroupArray>::SharedPtr signals_;
  rclcpp::Subscription<PredictedObjects>::SharedPtr output_;
};

double percentile(std::vector<double> v, double q)
{
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1) + 0.5)];
}

const char * label_name(uint8_t label)
{
  switch (label) {
    case ObjectClassification::CAR: return "car";
    case ObjectClassification::TRUCK: return "truck";
    case ObjectClassification::BUS: return "bus";
    case ObjectClassification::TRAILER: return "trailer";
    case ObjectClassification::MOTORCYCLE: return "motorcycle";
    case ObjectClassification::BICYCLE: return "bicycle";
    case ObjectClassification::PEDESTRIAN: return "pedestrian";
    default: return "unknown";
  }
}

size_t thread_count()
{
  size_t n = 0;
  for ([[maybe_unused]] const auto & entry : std::filesystem::directory_iterator("/proc/self/task")) ++n;
  return n;
}

// The threads by name, e.g. "dq.user,gc,lockstep_runner_p:2".
std::string thread_names()
{
  std::map<std::string, size_t> names;
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/task")) {
    std::ifstream comm(entry.path() / "comm");
    std::string name;
    std::getline(comm, name);
    ++names[name];
  }
  std::string out;
  for (const auto & [name, n] : names) out += (out.empty() ? "" : ",") + name + (n > 1 ? ":" + std::to_string(n) : "");
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    const Options o = parse(argc, argv);
    using Clock = std::chrono::steady_clock;
    const auto ms = [](Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); };

    auto t0 = Clock::now();
    const auto map = o.map_bin.empty() ? read_map(o.map_bag) : read_map_bin(o.map_bin);
    lockstep_runner::ReplayConfig config;
    config.bag_path = o.bag;
    config.replay_start_time = o.start;
    auto recorded = lockstep_runner::make_replayer(config);
    auto signals = lockstep_runner::make_recorded_traffic_signals(config);
    const Nanoseconds epoch = recorded->epoch();
    const auto threads_before = thread_count();
    auto t1 = Clock::now();
    std::unique_ptr<Predictor> predictor;
    if (o.impl == "rebuilt") predictor = std::make_unique<Rebuilt>(o, map);
    else predictor = std::make_unique<RealNode>(o, map);
    auto t2 = Clock::now();
    std::cerr << "read map and bags: " << ms(t1 - t0) << " ms, made " << o.impl << " (with the map): " << ms(t2 - t1)
              << " ms, threads " << threads_before << " -> " << thread_count() << std::endl;

    std::ofstream out;
    if (!o.out.empty()) out.open(o.out, std::ios::binary);
    rclcpp::Serialization<PredictedObjects> serialization;

    const auto end_ns = static_cast<Nanoseconds>(std::llround(o.end * 1e9));
    std::optional<builtin_interfaces::msg::Time> last_stamp;
    std::optional<TrafficLightGroupArray> latest_signal;
    std::vector<double> call_ms;
    size_t signal_messages = 0;
    std::map<std::string, size_t> label_totals;
    size_t total_paths = 0, total_objects = 0;
    for (Nanoseconds k = 0;; ++k) {
      const Nanoseconds t = k * o.frame_ns;
      if (t > end_ns) break;
      if (o.signals) {
        for (auto & message : signals->take_up_to(t)) {
          predictor->signal_arrived(message);
          latest_signal = std::move(message);
          ++signal_messages;
        }
      }
      auto message = recorded->at(t, lockstep_runner::EgoState{});
      if (!message || (last_stamp && message->header.stamp == *last_stamp)) continue;
      last_stamp = message->header.stamp;
      message->header.stamp = to_stamp(epoch + t);

      const auto begin = Clock::now();
      const auto predicted = predictor->predict(*message, latest_signal ? &*latest_signal : nullptr, epoch + t);
      call_ms.push_back(ms(Clock::now() - begin));

      rclcpp::SerializedMessage serialized;
      serialization.serialize_message(&predicted, &serialized);
      const auto & raw = serialized.get_rcl_serialized_message();
      if (out) {
        const uint64_t length = raw.buffer_length;
        out.write(reinterpret_cast<const char *>(&length), sizeof length);
        out.write(reinterpret_cast<const char *>(raw.buffer), static_cast<std::streamsize>(length));
      }
      std::map<std::string, size_t> labels;
      size_t paths = 0;
      for (const auto & object : predicted.objects) {
        const auto & c = object.classification;
        const auto best = std::max_element(c.begin(), c.end(), [](const auto & a, const auto & b) { return a.probability < b.probability; });
        ++labels[best == c.end() ? "none" : label_name(best->label)];
        paths += object.kinematics.predicted_paths.size();
      }
      std::cout << "t=" << t << " in=" << message->objects.size() << " out=" << predicted.objects.size() << " paths=" << paths
                << " bytes=" << raw.buffer_length << " signal_groups="
                << (latest_signal ? static_cast<long>(latest_signal->traffic_light_groups.size()) : -1L) << " labels=";
      for (const auto & [name, n] : labels) std::cout << name << ':' << n << ',';
      std::cout << '\n';
      for (const auto & [name, n] : labels) label_totals[name] += n;
      total_paths += paths;
      total_objects += predicted.objects.size();
    }
    double sum = 0.0;
    for (const auto x : call_ms) sum += x;
    std::cerr << o.impl << ": " << call_ms.size() << " calls, " << signal_messages << " signal messages, " << total_objects
              << " predicted objects, " << total_paths << " paths; labels";
    for (const auto & [name, n] : label_totals) std::cerr << ' ' << name << ':' << n;
    std::cerr << "\ncall time [ms]: mean " << (call_ms.empty() ? 0.0 : sum / call_ms.size()) << ", p50 "
              << percentile(call_ms, 0.5) << ", p95 " << percentile(call_ms, 0.95) << ", max "
              << (call_ms.empty() ? 0.0 : *std::max_element(call_ms.begin(), call_ms.end())) << ", total " << sum
              << "; threads at the end " << thread_count() << " (" << thread_names() << ")" << std::endl;
  } catch (const std::exception & error) {
    std::cerr << "error: " << error.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
