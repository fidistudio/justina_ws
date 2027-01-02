// Copyright 2026 Fidel Martinez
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


#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/plan_narrator.hpp"
#include "justina_executive/task_catalog.hpp"

using justina_executive::addOrder;
using justina_executive::CompiledPlan;
using justina_executive::narratePlan;
using justina_executive::PendingTask;
using justina_executive::Plan;
using justina_executive::PlanCompiler;
using justina_executive::PlanError;
using justina_executive::TaskCatalog;
using justina_executive::withoutRepeatedSearches;

namespace
{

using Args = std::map<std::string, std::string>;

[[nodiscard]] Plan planOf(std::initializer_list<std::pair<std::string, Args>> steps)
{
  Plan plan;
  for (const auto & [task, args] : steps) {
    auto & step = plan.emplace_back();
    step.task = task;
    for (const auto & [key, value] : args) {
      auto & arg = step.args.emplace_back();
      arg.key = key;
      arg.value = value;
    }
  }
  return plan;
}

/// The Tasks as they were said.
[[nodiscard]] std::vector<PendingTask> allOf(const Plan & orders)
{
  std::vector<PendingTask> pending;
  for (const auto & task : orders) {
    pending.push_back({task, pending.size()});
  }
  return pending;
}

class Plans : public testing::Test
{
protected:
  [[nodiscard]] std::string say(const Plan & plan) const {return narratePlan(plan, m_catalog);}

  /// The kind of error, or std::nullopt if the plan compiles.
  [[nodiscard]] std::optional<PlanError::Kind> errorOf(const Plan & plan) const
  {
    const auto compiled = m_compiler.compile(plan);
    const auto * error = std::get_if<PlanError>(&compiled);
    return error == nullptr ? std::nullopt : std::optional{error->kind};
  }

  TaskCatalog m_catalog{TaskCatalog::fromYaml(TASKS_FILE)};
  PlanCompiler m_compiler{m_catalog, "/trees/tasks.xml"};
};

}  // namespace

TEST_F(Plans, EachTaskIsASubTreeWithItsArguments)
{
  const auto compiled = m_compiler.compile(
    planOf({{"BringObject", {{"object", "coke"}, {"destination", "desk"}}},
      {"GoTo", {{"location", "entrance"}}}}));
  ASSERT_TRUE(std::holds_alternative<CompiledPlan>(compiled));
  const auto & xml = std::get<CompiledPlan>(compiled).plan;
  EXPECT_NE(xml.find("<include path=\"/trees/tasks.xml\"/>"), std::string::npos);
  const auto bring =
    xml.find("<SubTree ID=\"BringObject\" object=\"coke\" source=\"\" destination=\"desk\"/>");
  const auto go = xml.find("<SubTree ID=\"GoTo\" location=\"entrance\"/>");
  ASSERT_NE(go, std::string::npos);
  EXPECT_LT(bring, go);
}

TEST_F(Plans, WhatIsLeftOfAnOrderCountsTheTasksOfTheOrder)
{
  const auto compiled =
    m_compiler.compile(planOf({{"GoTo", {{"location", "entrance"}}}}), {2}, 3);
  ASSERT_TRUE(std::holds_alternative<CompiledPlan>(compiled));
  const auto & xml = std::get<CompiledPlan>(compiled).plan;
  const auto mark = xml.find("@step := 2");
  ASSERT_NE(mark, std::string::npos);
  EXPECT_LT(mark, xml.find("<SubTree ID=\"GoTo\""));
  EXPECT_NE(xml.find("@step := 3"), std::string::npos);
}

TEST_F(Plans, ThePlacesOfTheObjectsAreChecked)
{
  const auto compiled = m_compiler.compile(
    planOf({{"BringObject", {{"object", "coke"}, {"destination", "fridge"}}},
      {"GoTo", {{"location", "entrance"}}}}));
  ASSERT_TRUE(std::holds_alternative<CompiledPlan>(compiled));
  const auto & xml = std::get<CompiledPlan>(compiled).checks;
  EXPECT_NE(
    xml.find("<SubTree ID=\"CheckSource\" object=\"coke\" place=\"\"/>"), std::string::npos);
  EXPECT_NE(
    xml.find("<SubTree ID=\"CheckTable\" place=\"fridge\"/>"), std::string::npos);
  EXPECT_EQ(xml.find("entrance"), std::string::npos) << "GoTo needs no surface";
}

TEST_F(Plans, RejectsWhatIsNotInTheCatalog)
{
  const auto malformed = PlanError::Kind::Malformed;
  EXPECT_EQ(errorOf({}), malformed);
  EXPECT_EQ(errorOf(planOf({{"WashDishes", {}}})), malformed);
  EXPECT_EQ(errorOf(planOf({{"GoTo", {}}})), malformed);
  EXPECT_EQ(errorOf(planOf({{"GoTo", {{"location", "desk"}, {"speed", "fast"}}}})), malformed);
  EXPECT_EQ(errorOf(planOf({{"GoTo", {{"location", "desk\"/><Evil a=\""}}}})), malformed);
  EXPECT_EQ(errorOf(planOf({{"GoTo", {{"location", "the desk"}}}})), malformed);
  EXPECT_EQ(
    errorOf(planOf({{"GiveInformation", {{"information", "it\"/><Evil a=\""}}}})), malformed);
}

TEST_F(Plans, ATextIsAnyWords)
{
  const auto plan = planOf({{"GiveInformation",
        {{"information", "what's the time"}, {"person", "waving"}}}});
  EXPECT_EQ(errorOf(plan), std::nullopt);
  EXPECT_EQ(say(plan), "tell the person waving this, what's the time");
}

TEST_F(Plans, AnObjectIsTakenBeforeItIsLeft)
{
  const auto place = [](const std::string & object) {
      return std::pair{std::string{"PlaceObject"},
      Args{{"object", object}, {"destination", "desk"}}};
    };
  const std::pair pick{std::string{"PickObject"}, Args{{"object", "coke"}}};

  EXPECT_EQ(errorOf(planOf({pick, place("coke")})), std::nullopt);
  EXPECT_EQ(errorOf(planOf({place("coke")})), std::nullopt) << "she may hold it already";
  EXPECT_EQ(errorOf(planOf({pick, place("water")})), PlanError::Kind::Impossible);
  EXPECT_EQ(
    errorOf(planOf({pick, place("coke"), place("coke")})), PlanError::Kind::Impossible);
}

TEST_F(Plans, LookForAPersonOnce)
{
  const auto shorter = [this](const Plan & plan) {
      return say(withoutRepeatedSearches(plan, m_catalog));
    };
  const std::pair find{
    std::string{"FindPerson"}, Args{{"person", "Alex"}, {"location", "hallway"}}};
  const std::string guided{"guide the person Alex from the hallway to the fridge"};
  EXPECT_EQ(
    shorter(planOf({find, {"GuidePerson",
        {{"person", "Alex"}, {"source", "hallway"}, {"destination", "fridge"}}}})), guided);
  EXPECT_EQ(shorter(planOf({find, {"GuidePerson", {{"destination", "fridge"}}}})), guided);
}

TEST_F(Plans, KeepTheSearchesOfOtherPeople)
{
  const std::pair find{
    std::string{"FindPerson"}, Args{{"person", "Alex"}, {"location", "hallway"}}};
  const auto sizeWith = [&](const std::string & task, const Args & args) {
      return withoutRepeatedSearches(planOf({find, {task, args}}), m_catalog).size();
    };
  EXPECT_EQ(sizeWith("GuidePerson", {{"person", "Jane"}, {"destination", "fridge"}}), 2U);
  EXPECT_EQ(sizeWith("GiveInformation", {{"information", "x"}, {"location", "lab"}}), 2U);
  EXPECT_EQ(sizeWith("FindPerson", {{"person", "Jane"}}), 2U);
  EXPECT_EQ(sizeWith("GoTo", {{"location", "fridge"}}), 2U);
}

TEST_F(Plans, AnOrderThatFailsDoesNotStopTheOthers)
{
  Plan orders;
  addOrder(
    orders, planOf({{"GoTo", {{"location", "desk"}}}, {"GoTo", {{"location", "shelf"}}}}),
    m_catalog);
  addOrder(orders, planOf({{"GoTo", {{"location", "fridge"}}}}), m_catalog);
  ASSERT_EQ(orders.size(), 3U);
  EXPECT_EQ(orders[1].command_id, 1U);
  EXPECT_EQ(orders[2].command_id, 2U);

  const auto xml = m_compiler.compileTogether(orders, allOf(orders), 1.0);
  const auto shelf = xml.find("location=\"shelf\"");
  const auto fridge = xml.find("location=\"fridge\"");
  EXPECT_LT(xml.rfind("_skipIf=\"is_lost_1\"", shelf), shelf);
  EXPECT_GT(xml.rfind("_skipIf=\"is_lost_2\"", fridge), shelf);
  EXPECT_NE(
    xml.find("summary=\"go to the desk, and then go to the shelf\""), std::string::npos);
}

TEST_F(Plans, WhatSheTookIsWhatSheLeavesLater)
{
  Plan orders;
  addOrder(
    orders, planOf({{"BringObject", {{"object", "drinks"}, {"destination", "desk"}}}}), m_catalog);
  const auto scheduled = planOf(
    {{"PickObject", {{"object", "drinks"}}},
      {"PlaceObject", {{"object", "drinks"}, {"destination", "desk"}}}});
  std::vector<PendingTask> halves{{scheduled[0], 0, 10.0}, {scheduled[1], 0, 5.0}};
  for (auto & half : halves) {
    half.task.command_id = 1;
  }
  const auto xml = m_compiler.compileTogether(orders, halves, 0.5);
  // 20 s on the way, and to take it and to leave it.
  const auto seconds = 20 + m_catalog.find("PickObject")->seconds +
    m_catalog.find("PlaceObject")->seconds;
  EXPECT_NE(
    xml.find("seconds=\"" + std::to_string(std::lround(seconds)) + '"'), std::string::npos);
  // It is over when she leaves it.
  EXPECT_EQ(xml.find("@done .. '0;'"), xml.rfind("@done .. '0;'"));
  EXPECT_GT(xml.find("@done .. '0;'"), xml.find("PlaceObject"));
  EXPECT_NE(xml.find("object_id=\"{taken_1_drinks}\""), std::string::npos);
  EXPECT_NE(
    xml.find("<SubTree ID=\"PlaceObject\" object=\"{taken_1_drinks}\""), std::string::npos);
  EXPECT_NE(xml.find("summary=\"take the drinks to the desk\""), std::string::npos);
}

TEST_F(Plans, TheOperatorOfALaterOrderIsAtTheInstructionPoint)
{
  const auto sayAfterAnother = [this](const std::string & task, const Args & args) {
      Plan orders;
      addOrder(orders, planOf({{"GoTo", {{"location", "desk"}}}}), m_catalog);
      addOrder(orders, planOf({{task, args}}), m_catalog);
      return say({orders.back()});
    };
  EXPECT_EQ(
    sayAfterAnother("GuidePerson", {{"destination", "shelf"}}),
    "guide the person from the instruction point to the shelf");
  EXPECT_EQ(
    sayAfterAnother("GuidePerson", {{"source", "hallway"}, {"destination", "shelf"}}),
    "guide the person from the hallway to the shelf");
  EXPECT_EQ(
    sayAfterAnother("GiveInformation", {{"information", "the time"}}),
    "tell the person this, the time");
}

TEST_F(Plans, AreSaidInWords)
{
  EXPECT_EQ(
    say(planOf({{"BringObject", {{"object", "coke"}, {"destination", "white_table"}}},
      {"GoTo", {{"location", "entrance"}}}})),
    "take the coke to the white table, and then go to the entrance");
  EXPECT_EQ(
    say(planOf({{"BringObject",
      {{"object", "chips"}, {"source", "work_desk"}, {"destination", "desk"}}}})),
    "take the chips from the work desk to the desk");
  EXPECT_EQ(
    say(planOf({{"GuidePerson", {{"person", "wearing_red"}, {"destination", "entrance"}}}})),
    "guide the person wearing red to the entrance");
}
