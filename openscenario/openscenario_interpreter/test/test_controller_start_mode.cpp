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

#include <openscenario_interpreter/syntax/controller.hpp>
#include <openscenario_interpreter/syntax/object_controller.hpp>

#include <gtest/gtest.h>

using namespace openscenario_interpreter;

TEST(ControllerStartMode, DefaultPreservesEngagementBarrier)
{
  Scope scope(nullptr, nullptr);
  pugi::xml_document document;
  ASSERT_TRUE(document.load_string(
    R"(<Controller name="Autoware"><Properties><Property name="isEgo" value="true"/></Properties></Controller>)"));
  Controller controller(document.child("Controller"), scope);
  EXPECT_FALSE(controller.startsAtPlanning());
}

TEST(ControllerStartMode, ReadsScenarioObjectControllerProperty)
{
  Scope scope(nullptr, nullptr);
  pugi::xml_document document;
  ASSERT_TRUE(document.load_string(
    R"(<ObjectController><Controller name="ego"><Properties>
      <Property name="isEgo" value="true"/>
      <Property name="scenarioStartMode" value="PLANNING"/>
    </Properties></Controller></ObjectController>)"));
  ObjectController controller(document.child("ObjectController"), scope);
  ASSERT_TRUE(controller.isAutoware());
  EXPECT_TRUE(controller.as<Controller>().startsAtPlanning());
}

TEST(ControllerStartMode, ExplicitLegacyMode)
{
  Scope scope(nullptr, nullptr);
  pugi::xml_document document;
  ASSERT_TRUE(document.load_string(
    R"(<Controller name="ego"><Properties>
      <Property name="isEgo" value="true"/>
      <Property name="scenarioStartMode" value="after_engage"/>
    </Properties></Controller>)"));
  EXPECT_FALSE(Controller(document.child("Controller"), scope).startsAtPlanning());
}

TEST(ControllerStartMode, RejectsRemovedRouteRequestMode)
{
  Scope scope(nullptr, nullptr);
  pugi::xml_document document;
  ASSERT_TRUE(document.load_string(
    R"(<Controller name="ego"><Properties>
      <Property name="isEgo" value="true"/>
      <Property name="scenarioStartMode" value="after_route_request"/>
    </Properties></Controller>)"));
  EXPECT_THROW(Controller(document.child("Controller"), scope), SyntaxError);
}

TEST(ControllerStartMode, RejectsNpcProperty)
{
  Scope scope(nullptr, nullptr);
  pugi::xml_document document;
  ASSERT_TRUE(document.load_string(
    R"(<Controller name="npc"><Properties>
      <Property name="scenarioStartMode" value="PLANNING"/>
    </Properties></Controller>)"));
  EXPECT_THROW(Controller(document.child("Controller"), scope), SyntaxError);
}
