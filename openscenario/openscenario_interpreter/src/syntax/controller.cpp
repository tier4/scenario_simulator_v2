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

#include <openscenario_interpreter/reader/attribute.hpp>
#include <openscenario_interpreter/reader/element.hpp>
#include <openscenario_interpreter/simulator_core.hpp>
#include <openscenario_interpreter/syntax/controller.hpp>
#include <openscenario_interpreter/syntax/string.hpp>
#include <traffic_simulator/api/api.hpp>

namespace openscenario_interpreter
{
inline namespace syntax
{
Controller::Controller(const pugi::xml_node & node, Scope & scope)
: Scope(readAttribute<String>("name", node, scope), scope),
  parameter_declarations(
    readElement<ParameterDeclarations>("ParameterDeclarations", node, local())),
  properties(readElement<Properties>("Properties", node, local()))
{
  startsAtPlanning();  // Validate the extension before launching Autoware.
}

auto Controller::isAutoware() const & -> bool
{
  return properties.get<Boolean>("isEgo") or name == traffic_simulator::VehicleBehavior::autoware();
}

auto Controller::startsAtPlanning() const -> bool
{
  const auto mode = properties.get<std::string>("scenarioStartMode", "after_engage");
  if (mode != "after_engage" && mode != "PLANNING") {
    throw SyntaxError(
      "Invalid scenarioStartMode: ", mode, ". Expected after_engage or PLANNING.");
  }
  if (properties.contains("scenarioStartMode") && !isAutoware()) {
    throw SyntaxError("scenarioStartMode is only supported for an Autoware controller.");
  }
  return mode == "PLANNING";
}
}  // namespace syntax
}  // namespace openscenario_interpreter
