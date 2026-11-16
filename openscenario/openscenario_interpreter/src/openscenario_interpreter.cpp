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

#define OPENSCENARIO_INTERPRETER_NO_EXTENSION

#include <algorithm>
#include <boost/json.hpp>
#include <cstdint>
#include <get_parameter/get_parameter.hpp>
#include <openscenario_interpreter/openscenario_interpreter.hpp>
#include <openscenario_interpreter/record.hpp>
#include <openscenario_interpreter/syntax/object_controller.hpp>
#include <openscenario_interpreter/syntax/parameter_value_distribution.hpp>
#include <openscenario_interpreter/syntax/scenario_definition.hpp>
#include <openscenario_interpreter/syntax/scenario_object.hpp>
#include <openscenario_interpreter/syntax/speed_condition.hpp>
#include <openscenario_interpreter/utility/overload.hpp>
#include <openscenario_interpreter/visualization_buffer.hpp>
#include <sstream>
#include <status_monitor/status_monitor.hpp>
#include <traffic_simulator/api/configuration.hpp>
#include <traffic_simulator/data_type/lanelet_pose.hpp>

#define DECLARE_PARAMETER(IDENTIFIER) \
  declare_parameter<decltype(IDENTIFIER)>(#IDENTIFIER, IDENTIFIER)

#define GET_PARAMETER(IDENTIFIER) get_parameter(#IDENTIFIER, IDENTIFIER)

namespace openscenario_interpreter
{
namespace
{
auto bag_path_from(const std::string & osc_path) -> std::string
{
  return std::filesystem::path(osc_path).replace_extension("").string();
}
}  // namespace

Interpreter::Interpreter(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("openscenario_interpreter", options),
  publisher_of_context(create_publisher<Context>("context", rclcpp::QoS(1).transient_local())),
  evaluate_time_publisher(create_publisher<tier4_simulation_msgs::msg::UserDefinedValue>(
    "/simulation/interpreter/execution_time/evaluate", rclcpp::QoS(1).transient_local())),
  update_time_publisher(create_publisher<tier4_simulation_msgs::msg::UserDefinedValue>(
    "/simulation/interpreter/execution_time/update", rclcpp::QoS(1).transient_local())),
  output_time_publisher(create_publisher<tier4_simulation_msgs::msg::UserDefinedValue>(
    "/simulation/interpreter/execution_time/output", rclcpp::QoS(1).transient_local())),
  local_frame_rate(30),
  local_real_time_factor(1.0),
  osc_path(""),
  output_directory("/tmp"),
  publish_empty_context(false),
  publish_visualization(false),
  record(false),
  record_option(""),
  record_storage_id(""),
  post_process_command(""),
  post_process_timeout(60),
  post_process_client_node(std::make_shared<rclcpp::Node>(
    "openscenario_interpreter_post_process_client")),
  post_process_client(
    post_process_client_node
      ->create_client<openscenario_interpreter_msgs::srv::PostProcess>(
        "/scenario_post_processor/post_process")),
  scenario_runtime(std::make_shared<ScenarioRuntime>())
{
  DECLARE_PARAMETER(local_frame_rate);
  DECLARE_PARAMETER(local_real_time_factor);
  DECLARE_PARAMETER(osc_path);
  DECLARE_PARAMETER(output_directory);
  DECLARE_PARAMETER(publish_empty_context);
  DECLARE_PARAMETER(publish_visualization);
  DECLARE_PARAMETER(record);
  DECLARE_PARAMETER(record_option);
  DECLARE_PARAMETER(record_storage_id);
  DECLARE_PARAMETER(post_process_command);
  DECLARE_PARAMETER(post_process_timeout);

  SpeedCondition::compatibility =
    boost::lexical_cast<Compatibility>(common::getParameter<std::string>(
      get_node_parameters_interface(), "speed_condition", "legacy"));
}

Interpreter::~Interpreter() {}

auto Interpreter::currentLocalFrameRate() const -> std::chrono::milliseconds
{
  return std::chrono::milliseconds(static_cast<unsigned int>(1 / local_frame_rate * 1000));
}

auto Interpreter::currentScenarioDefinition() const -> const std::shared_ptr<ScenarioDefinition> &
{
  return scenarios.front();
}

auto Interpreter::makeCurrentConfiguration() -> traffic_simulator::Configuration
{
  const auto logic_file = currentScenarioDefinition()->road_network.logic_file;
  const auto is_directly_lanelet2_map_file =
    not logic_file.isDirectory() and logic_file.filepath.extension() == ".osm";
  const auto map_files_path =
    is_directly_lanelet2_map_file ? logic_file.filepath.parent_path() : logic_file;

  // XXX DIRTY HACK!!!
  auto configuration = is_directly_lanelet2_map_file
                         ? traffic_simulator::Configuration(
                             map_files_path, logic_file.filepath.filename().string(), osc_path)
                         : traffic_simulator::Configuration(map_files_path, osc_path);
  // Headless in-process operation (the `headless` parameter, set by the pybind facade and the
  // lockstep runner): no ZeroMQ sensor-sim backend. The ego is the HeadlessEgoEntity; NPCs and
  // traffic lights are computed in traffic_simulator itself.
  configuration.standalone_mode =
    common::getParameter<bool>(get_node_parameters_interface(), "headless", false);
  return configuration;
}

auto Interpreter::on_configure(const rclcpp_lifecycle::State &) -> Result
{
  return withExceptionHandler(
    [](auto &&...) {
      return Interpreter::Result::FAILURE;  // => Unconfigured
    },
    [this]() {
      /*
         The scenario_test_runner that launched this node considers that "the
         scenario is not expected to finish" or "an abnormality has occurred
         that prevents the interpreter from terminating itself" after the
         specified time (specified by --global-timeout), and deactivates this
         node.
      */
      result = common::junit::Failure(
        "Timeout",
        "The simulation time has exceeded the time specified by the scenario_test_runner.");

      // In headless (SSV2_HEADLESS_EGO / pybind) mode parameters arrive synchronously via
      // NodeOptions.parameter_overrides, so the "wait for the async parameter service" sleep is
      // unnecessary — and at one-scenario-per-process x N cases it would dominate the eval budget.
      // NOTE: read `headless` from THIS node's parameter interface (where HeadlessRunner's
      // append_parameter_override lives), not common::getParameter()'s separate global node — the
      // override never reaches that global node, so the plain overload always saw false and the
      // sleep ran even in headless mode (measured: configure ~1001 ms/scenario).
      if (not common::getParameter<bool>(get_node_parameters_interface(), "headless", false)) {
        std::this_thread::sleep_for(std::chrono::seconds(1));  // NOTE: Wait for parameters to be set.
      }

      GET_PARAMETER(local_frame_rate);
      GET_PARAMETER(local_real_time_factor);
      GET_PARAMETER(osc_path);
      GET_PARAMETER(output_directory);
      GET_PARAMETER(publish_empty_context);
      GET_PARAMETER(record);
      GET_PARAMETER(publish_visualization);
      GET_PARAMETER(record_option);
      GET_PARAMETER(record_storage_id);
      GET_PARAMETER(post_process_command);
      GET_PARAMETER(post_process_timeout);

      script = std::make_shared<OpenScenario>(osc_path, scenario_runtime);

      common::status_monitor.updateThreshold(
        std::chrono::seconds(common::getParameter<std::int64_t>("status_monitor_threshold", 10)));

      // CanonicalizedLaneletPose is also used on the OpenScenarioInterpreter side as NativeLanePose.
      // so canonicalization takes place here - it uses the value of the consider_pose_by_road_slope parameter
      traffic_simulator::lanelet_pose::CanonicalizedLaneletPose::setConsiderPoseByRoadSlope(
        common::getParameter<bool>("consider_pose_by_road_slope"));

      if (script->category.is<ScenarioDefinition>()) {
        scenarios = {std::dynamic_pointer_cast<ScenarioDefinition>(script->category)};
      } else if (script->category.is<ParameterValueDistribution>()) {
        throw Error(
          "ParameterValueDistribution cannot be processed by openscenario_interpreter alone. "
          "Give a preprocessed scenario using openscenario_preprocessor together");
      } else {
        throw SyntaxError(
          "Unsupported member of OpenScenarioCategory group is defined in the scenario file");
      }

      return Interpreter::Result::SUCCESS;  // => Inactive
    });
}

auto Interpreter::evaluateFrame() -> void
{
  // One simulation frame: evaluate the storyboard (or, before the scenario starts, activate the
  // non-user-defined controllers once every Autoware ego is engaged), advance traffic_simulator,
  // and publish the context. Extracted from the on_activate wall-timer lambda so it can also be
  // driven step-by-step from the headless pybind path (openscenario_python) without spinning.
  const auto evaluate_time = execution_timer.invoke("evaluate", [this]() {
    if (std::isnan(evaluateSimulationTime())) {
      if (std::all_of(
            currentScenarioDefinition()->entities.begin(),
            currentScenarioDefinition()->entities.end(), [this](const auto & each) {
              return std::apply(
                [this](const auto & name, const Object & object) {
                  return not object.is<ScenarioObject>() or
                         not object.as<ScenarioObject>().is_added or
                         not object.as<ScenarioObject>().object_controller.isAutoware() or
                         NonStandardOperation::isEngaged(name);
                },
                each);
            })) {
        activateNonUserDefinedControllers();
      }
    } else if (currentScenarioDefinition()) {
      currentScenarioDefinition()->evaluate();
    } else {
      throw Error("No script evaluable.");
    }
  });

  const auto update_time = execution_timer.invoke("update", []() { SimulatorCore::update(); });

  const auto output_time = execution_timer.invoke("output", [this]() {
    publishCurrentContext();
    VisualizationBuffer::flush();
  });

  auto generate_double_user_defined_value_message = [](double value) {
    tier4_simulation_msgs::msg::UserDefinedValue message;
    message.type.data = tier4_simulation_msgs::msg::UserDefinedValueType::DOUBLE;
    message.value = std::to_string(value);
    return message;
  };
  evaluate_time_publisher->publish(generate_double_user_defined_value_message(
    std::chrono::duration<double>(evaluate_time).count()));
  update_time_publisher->publish(generate_double_user_defined_value_message(
    std::chrono::duration<double>(update_time).count()));
  output_time_publisher->publish(generate_double_user_defined_value_message(
    std::chrono::duration<double>(output_time).count()));

  // In manual-step (headless) mode there is no wall-timer, so only check frame overrun when the
  // timer exists (i.e. the scenario_test_runner-style spun path).
  if (timer) {
    if (auto time_until_trigger = timer->time_until_trigger(); time_until_trigger.count() < 0) {
      /*
        Ideally, the scenario should be terminated with an error if the total
        time for the ScenarioDefinition evaluation and the traffic_simulator's
        updateFrame exceeds the time allowed for a single frame. However, we
        have found that many users are in environments where it is not possible
        to run the simulator stably at 30 FPS (the default setting) while
        running Autoware. In order to prioritize comfortable daily use, we
        decided to give up full reproducibility of the scenario and only provide
        warnings.
      */
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Your machine is not powerful enough to run the scenario at the specified frame rate ("
          << local_frame_rate << " Hz). Current frame execution exceeds "
          << -time_until_trigger.count() / 1.e6 << " milliseconds.");
    }
  }
}

auto Interpreter::step() -> StepOutcome
{
  return withExceptionHandler(
    [this](auto &&...) -> StepOutcome {
      publishCurrentContext();
      return StepOutcome::terminated;
    },
    [this]() -> StepOutcome {
      evaluateFrame();
      return StepOutcome::running;
    });
}

auto Interpreter::resultKind() const -> std::string
{
  return std::visit(
    overload(
      [](const common::junit::Pass &) -> std::string { return "Pass"; },
      [](const common::junit::Failure &) -> std::string { return "Failure"; },
      [](const common::junit::Error &) -> std::string { return "Error"; }),
    result);
}

auto Interpreter::on_activate(const rclcpp_lifecycle::State &) -> Result
{
  auto evaluate_storyboard = [this]() {
    withExceptionHandler(
      [this](auto &&...) {
        publishCurrentContext();
        VisualizationBuffer::flush();
        deactivate();
      },
      [this]() { evaluateFrame(); });
  };

  if (scenarios.empty()) {
    return Result::FAILURE;
  } else {
    return withExceptionHandler(
      [this](auto &&...) {
        publishCurrentContext();
        reset();
        return Interpreter::Result::FAILURE;  // => Inactive
      },
      [&]() {
        if (record) {
          std::vector<std::string> options{"-a", "-o", bag_path_from(osc_path)};

          if (not record_storage_id.empty()) {
            options.insert(options.end(), {"-s", record_storage_id});
          }

          if (not record_option.empty()) {
            // split the record_option string with space.
            std::istringstream iss(record_option);
            std::copy(
              std::istream_iterator<std::string>(iss), std::istream_iterator<std::string>(),
              std::back_inserter(options));
          }

          record::start(options);
        }

        SimulatorCore::activate(
          shared_from_this(), makeCurrentConfiguration(), local_real_time_factor, local_frame_rate);

        if (publish_visualization) {
          /*
             Markers are republished every frame while their condition is
             evaluated. Giving them a lifetime lets the ones that are no longer
             updated expire instead of staying in Rviz forever.

             A lifetime of exactly one frame period made the markers blink
             slightly even when no frame was late, because the arrival of the
             next message jitters. Two frame periods absorb that jitter, while
             a frame that is late by more than one period still shows up as a
             blink of the markers.
          */
          VisualizationBuffer::activate(
            shared_from_this(), rclcpp::Duration(2 * currentLocalFrameRate()));
        }

        /*
           DIRTY HACK!

           Since traffic_simulator is initially in an undefined internal state,
           it will not have the necessary information to transition from
           Autoware's INITIALIZING state to the WAITING_FOR_ROUTE state unless
           it calls updateFrame at least once. This means that the simulation
           cannot start at exactly zero simulation time, which is a serious
           problem that must be solved in the future.
        */
        SimulatorCore::update();

        execution_timer.clear();

        publisher_of_context->on_activate();
        evaluate_time_publisher->on_activate();
        update_time_publisher->on_activate();
        output_time_publisher->on_activate();

        assert(publisher_of_context->is_activated());

        if (currentScenarioDefinition()) {
          currentScenarioDefinition()->storyboard.init.evaluateInstantaneousActions();

          for (const auto & [name, object] : currentScenarioDefinition()->entities) {
            if (
              object.template is<ScenarioObject>() and
              object.template as<ScenarioObject>().is_added and
              object.template as<ScenarioObject>().object_controller.isAutoware()) {
              NonStandardOperation::engage(name);
            }
          }
        } else {
          throw Error("No script evaluable.");
        }

        if (not common::getParameter<bool>(get_node_parameters_interface(), "headless", false)) {
          timer = create_wall_timer(currentLocalFrameRate(), evaluate_storyboard);
        }

        return Interpreter::Result::SUCCESS;  // => Active
      });
  }
}

auto Interpreter::on_deactivate(const rclcpp_lifecycle::State &) -> Result
{
  reset();

  return Interpreter::Result::SUCCESS;  // => Inactive
}

auto Interpreter::on_cleanup(const rclcpp_lifecycle::State &) -> Result
{
  scenarios.clear();
  script.reset();
  return Interpreter::Result::SUCCESS;  // => Unconfigured
}

auto Interpreter::on_error(const rclcpp_lifecycle::State &) -> Result
{
  reset();

  return Interpreter::Result::SUCCESS;  // => Unconfigured
}

auto Interpreter::on_shutdown(const rclcpp_lifecycle::State &) -> Result
{
  timer.reset();
  scenarios.clear();
  script.reset();
  VisualizationBuffer::deactivate();
  common::status_monitor.overrideThreshold(
    simulator_core_shutdown_threshold, SimulatorCore::deactivate);
  return Interpreter::Result::SUCCESS;  // => Finalized
}

auto Interpreter::publishCurrentContext() const -> void
{
  Context context;
  {
    boost::json::monotonic_resource mr;
    boost::json::object json(&mr);
    context.stamp = now();
    if (publish_empty_context) {
      context.data = "";
    } else {
      context.data = boost::json::serialize(json << *script);
    }
    context.time = evaluateSimulationTime();
  }

  publisher_of_context->publish(context);
}

auto Interpreter::reset() -> void
{
  timer.reset();  // Stop scenario evaluation

  if (publisher_of_context->is_activated()) {
    publisher_of_context->on_deactivate();
  }
  if (evaluate_time_publisher->is_activated()) {
    evaluate_time_publisher->on_deactivate();
  }
  if (update_time_publisher->is_activated()) {
    update_time_publisher->on_deactivate();
  }
  if (output_time_publisher->is_activated()) {
    output_time_publisher->on_deactivate();
  }

  VisualizationBuffer::deactivate();

  /*
  Interpreter::reset() and Interpreter::on_shutdown() functions are slow,
  because they call in sequence:
  openscenario_interpreter::SimulatorCore::deactivate()
  traffic_simulator::API::despawnEntities()
  traffic_simulator::API::despawn()
  traffic_simulator:entity::EntityManager::despawnEntity()
  concealer::FieldOperatorApplication::~FieldOperatorApplication()
  The destructor waits for autoware process group to die.
  */
  common::status_monitor.overrideThreshold(
    simulator_core_shutdown_threshold, SimulatorCore::deactivate);

  scenarios.pop_front();

  // NOTE: Error on simulation is not error of the interpreter; so we print error messages into
  // INFO_STREAM.
  std::visit(
    overload(
      [&](const common::junit::Pass & result) { RCLCPP_INFO_STREAM(get_logger(), result); },
      [&](const common::junit::Failure & result) { RCLCPP_INFO_STREAM(get_logger(), result); },
      [&](const common::junit::Error & result) { RCLCPP_INFO_STREAM(get_logger(), result); }),
    result);

  if (record) {
    /*
    openscenario_interpreter::record::stop() is also slower,
    as it sleeps for 3s and then waits until rosbag saving is finished.
    */
    common::status_monitor.overrideThreshold(simulator_core_shutdown_threshold, record::stop);
  }

  if (record and not post_process_command.empty()) {
    if (not post_process_client->wait_for_service(std::chrono::milliseconds(100))) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "post_process_command is set but the post-process service is not advertised; skipping");
      return;
    }

    const auto result_str = std::visit(
      overload(
        [](const common::junit::Pass &) { return std::string("Pass"); },
        [](const common::junit::Failure &) { return std::string("Failure"); },
        [](const common::junit::Error &) { return std::string("Error"); }),
      result);

    auto request =
      std::make_shared<openscenario_interpreter_msgs::srv::PostProcess::Request>();
    request->command = post_process_command;
    request->osc_path = osc_path;
    request->bag_path = bag_path_from(osc_path);
    request->output_directory = output_directory;
    request->record_storage_id = record_storage_id;
    request->result = result_str;
    request->timeout_seconds = post_process_timeout;

    common::status_monitor.overrideThreshold(
      std::chrono::seconds(post_process_timeout),
      [&]() {
        auto future = post_process_client->async_send_request(request);
        // NOTE: Spin on the dedicated client node so that the main interpreter
        // executor (already running on_deactivate -> reset) does not get re-entered.
        const auto code = rclcpp::spin_until_future_complete(
          post_process_client_node, future,
          std::chrono::seconds(post_process_timeout));
        if (code == rclcpp::FutureReturnCode::SUCCESS) {
          const auto response = future.get();
          if (not response->success) {
            RCLCPP_WARN_STREAM(
              get_logger(), "post-process reported failure: " << response->message);
          }
        } else {
          RCLCPP_WARN(
            get_logger(),
            "post-process service did not return within timeout");
        }
      });
  }
}
}  // namespace openscenario_interpreter
