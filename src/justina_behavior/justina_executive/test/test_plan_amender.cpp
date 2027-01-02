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

#include <initializer_list>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "justina_executive/plan_amender.hpp"

using justina_executive::amendOrders;
using justina_executive::amendPlan;
using justina_executive::parseTaken;
using justina_executive::Plan;
using justina_executive::TaskCatalog;
using justina_interfaces::msg::ParamPatch;

namespace
{

/// "BringObject object=coke destination=desk; GoTo location=fridge", args in any order.
[[nodiscard]] std::string write(const Plan & plan)
{
  std::string text;
  for (const auto & task : plan) {
    std::map<std::string, std::string> args;
    for (const auto & arg : task.args) {
      args[arg.key] = arg.value;
    }
    text += (text.empty() ? "" : "; ") + task.task;
    for (const auto & [key, value] : args) {
      text += ' ' + key + '=' + value;
    }
  }
  return text;
}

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

[[nodiscard]] ParamPatch change(
  const std::string & parameter, const std::string & from, const std::string & to)
{
  ParamPatch patch;
  patch.parameter = parameter;
  patch.old_value = from;
  patch.new_value = to;
  return patch;
}

class Amend : public testing::Test
{
protected:
  [[nodiscard]] justina_executive::Amendment amend(
    const Plan & plan, std::size_t step, const std::string & taken,
    const std::optional<ParamPatch> & patch) const
  {
    return amendPlan(plan, {.step = step, .taken = parseTaken(taken)}, patch, m_catalog);
  }

  TaskCatalog m_catalog{TaskCatalog::fromYaml(TASKS_FILE)};
  Plan m_bring{planOf({{"BringObject", {{"object", "coke"}, {"destination", "desk"}}}})};
};

}  // namespace

TEST_F(Amend, AnotherObjectBeforeTakingTheFirst)
{
  const auto result = amend(m_bring, 0, "", change("object", "coke", "chips"));
  EXPECT_EQ(write(result.rest), "BringObject destination=desk object=chips");
  EXPECT_EQ(result.order, result.rest);
  EXPECT_FALSE(result.leftover);
}

TEST_F(Amend, AnotherObjectWithTheFirstInTheHand)
{
  const auto result = amend(m_bring, 0, "0,coke,white_table;", change("object", "coke", "chips"));
  EXPECT_EQ(write(result.rest), "BringObject destination=desk object=chips");
  ASSERT_TRUE(result.leftover);
  EXPECT_EQ(result.leftover->id, "coke");
  EXPECT_EQ(result.leftover->from, "white_table");
}

TEST_F(Amend, AnotherDestinationKeepsWhatSheHolds)
{
  const auto drinks = planOf({{"BringObject", {{"object", "drinks"}, {"destination", "desk"}}}});
  const auto result =
    amend(drinks, 0, "0,coke,white_table;", change("destination", "desk", "shelf"));
  // The coke, and not any other drink.
  EXPECT_EQ(
    write(result.rest), "BringObject destination=shelf object=coke source=white_table");
  EXPECT_EQ(write(result.order), "BringObject destination=shelf object=drinks");
  EXPECT_FALSE(result.leftover);
}

TEST_F(Amend, TheObjectThatSheHoldsMayBeTheNewOne)
{
  const auto drinks = planOf({{"BringObject", {{"object", "drinks"}, {"destination", "desk"}}}});
  EXPECT_FALSE(
    amend(drinks, 0, "0,coke,white_table;", change("object", "drinks", "coke")).leftover);
}

TEST_F(Amend, AnotherSourceMeansAnotherObject)
{
  const auto plan = planOf(
    {{"BringObject", {{"object", "coke"}, {"source", "shelf"}, {"destination", "desk"}}}});
  const auto result = amend(plan, 0, "0,coke,shelf;", change("source", "shelf", "fridge"));
  EXPECT_EQ(write(result.rest), "BringObject destination=desk object=coke source=fridge");
  EXPECT_TRUE(result.leftover);
  EXPECT_FALSE(amend(m_bring, 0, "0,coke,shelf;", change("source", "", "shelf")).leftover);
}

TEST_F(Amend, WhatSheLeftIsWhereTheKnowledgeBaseSays)
{
  const auto plan = planOf(
    {{"BringObject", {{"object", "coke"}, {"source", "fridge"}, {"destination", "desk"}}}});
  const auto result = amend(plan, 1, "0,coke,fridge;", change("destination", "desk", "shelf"));
  EXPECT_EQ(write(result.rest), "BringObject destination=shelf object=coke");
  EXPECT_FALSE(result.leftover);
}

TEST_F(Amend, WithoutAChangeOnlyWhatIsLeft)
{
  const auto plan = planOf(
    {{"GoTo", {{"location", "fridge"}}},
      {"BringObject", {{"object", "coke"}, {"destination", "desk"}}},
      {"GoTo", {{"location", "entrance"}}}});
  EXPECT_EQ(
    write(amend(plan, 1, "", std::nullopt).rest),
    "BringObject destination=desk object=coke; GoTo location=entrance");
  EXPECT_EQ(write(amend(plan, 2, "1,coke,shelf;", std::nullopt).rest), "GoTo location=entrance");
  EXPECT_TRUE(amend(plan, 3, "1,coke,shelf;", std::nullopt).rest.empty());
}

TEST_F(Amend, ThePlaceChangesInEveryTaskAndSheGoesThere)
{
  const auto plan = planOf(
    {{"GoTo", {{"location", "kitchen"}}}, {"FindPerson", {}},
      {"FindObject", {{"object", "coke"}, {"location", "kitchen"}}}});
  EXPECT_EQ(
    write(amend(plan, 2, "", change("location", "kitchen", "office")).rest),
    "GoTo location=office; FindPerson; FindObject location=office object=coke");
}

TEST_F(Amend, WhatNobodySaidGoesToTheRunningTask)
{
  const auto plan = planOf({{"FindPerson", {}}, {"FindPerson", {}}});
  EXPECT_EQ(
    write(amend(plan, 1, "", change("person", "", "Alex")).order),
    "FindPerson; FindPerson person=Alex");
  EXPECT_EQ(
    write(amend(plan, 2, "", change("person", "", "Alex")).order),
    "FindPerson person=Alex; FindPerson");
}

TEST_F(Amend, TwoObjectsInTheHands)
{
  const auto plan = planOf(
    {{"PickObject", {{"object", "coke"}}}, {"PickObject", {{"object", "water"}}},
      {"PlaceObject", {{"object", "coke"}, {"destination", "desk"}}},
      {"PlaceObject", {{"object", "water"}, {"destination", "desk"}}}});
  const std::string taken{"0,coke,shelf;1,water,fridge;"};
  const auto result = amend(plan, 2, taken, change("object", "coke", "chips"));
  EXPECT_EQ(
    write(result.rest),
    "PickObject object=chips; PickObject object=water source=fridge; "
    "PlaceObject destination=desk object=chips; PlaceObject destination=desk object=water");
  ASSERT_TRUE(result.leftover);
  EXPECT_EQ(result.leftover->id, "coke");
  EXPECT_EQ(
    write(amend(plan, 3, taken, std::nullopt).rest),
    "PickObject object=water source=fridge; PlaceObject destination=desk object=water");
}

TEST_F(Amend, WhatSheAlreadyLeftHasToBeTakenAgain)
{
  const auto plan = planOf(
    {{"PickObject", {{"object", "coke"}}},
      {"PlaceObject", {{"object", "coke"}, {"destination", "desk"}}},
      {"GoTo", {{"location", "entrance"}}}});
  EXPECT_EQ(
    write(amend(plan, 2, "0,coke,shelf;", change("destination", "desk", "fridge")).rest),
    "BringObject destination=fridge object=coke; GoTo location=entrance");
}

TEST(ParseTaken, OnlyWhatTakeObjectWrites)
{
  EXPECT_TRUE(parseTaken("").empty());
  const auto taken = parseTaken("0,coke,white_table;12,water,fridge;");
  ASSERT_EQ(taken.size(), 2U);
  EXPECT_EQ(taken[1].step, 12U);
  EXPECT_EQ(taken[1].id, "water");
  EXPECT_EQ(taken[1].from, "fridge");
  for (const auto * text : {"coke,desk;", "0,coke;", "1.5,coke,desk;", "0,,desk;"}) {
    EXPECT_THROW(std::ignore = parseTaken(text), std::invalid_argument) << text;
  }
}

TEST_F(Amend, WhatIsLeftKeepsItsNumberInTheOrder)
{
  const auto plan = planOf(
    {{"GoTo", {{"location", "fridge"}}},
      {"BringObject", {{"object", "coke"}, {"destination", "desk"}}},
      {"GoTo", {{"location", "entrance"}}}});
  const auto result = amend(plan, 1, "", std::nullopt);
  EXPECT_EQ(
    write(result.rest), "BringObject destination=desk object=coke; GoTo location=entrance");
  EXPECT_EQ(result.steps, (std::vector<std::size_t>{1, 2}));
}

/// Three orders: coke to the desk, apple to the desk, and count the people of the hallway.
class AmendSeveral : public Amend
{
protected:
  AmendSeveral()
  {
    m_orders[0].command_id = 1;
    m_orders[1].command_id = 2;
    m_orders[2].command_id = 3;
  }

  [[nodiscard]] static std::string left(const justina_executive::OrdersAmendment & amendment)
  {
    Plan plan;
    for (const auto & pending : amendment.pending) {
      plan.push_back(pending.task);
    }
    return write(plan);
  }

  Plan m_orders{planOf(
      {{"BringObject", {{"object", "coke"}, {"destination", "desk"}}},
        {"BringObject", {{"object", "apple"}, {"destination", "desk"}}},
        {"CountPeople", {{"location", "hallway"}}}})};
};

TEST_F(AmendSeveral, OnlyTheOrderThatThePersonSaysChanges)
{
  auto patch = change("destination", "desk", "shelf");
  patch.command_id = 2;
  const auto result =
    amendOrders(m_orders, {.done = {}, .lost = {}, .taken = {}}, patch, m_catalog);
  EXPECT_EQ(
    left(result), "BringObject destination=desk object=coke; "
    "BringObject destination=shelf object=apple; CountPeople location=hallway");
  EXPECT_EQ(write(result.changed.order), "BringObject destination=shelf object=apple");
}

TEST_F(AmendSeveral, BetweenTwoOrdersThePersonHasToSay)
{
  const auto result = amendOrders(
    m_orders, {.done = {}, .lost = {}, .taken = {}}, change("destination", "desk", "shelf"),
    m_catalog);
  EXPECT_TRUE(result.isAmbiguous);
  EXPECT_TRUE(result.changed.order.empty());
}

TEST_F(AmendSeveral, TheOnlyOneThatHasTheValueChanges)
{
  const auto result = amendOrders(
    m_orders, {.done = {0}, .lost = {}, .taken = {}},
    change("object", "apple", "chips"), m_catalog);
  EXPECT_EQ(
    left(result), "BringObject destination=desk object=chips; CountPeople location=hallway");
}

TEST_F(AmendSeveral, AnOrderThatIsOverDoesNotCount)
{
  const auto result = amendOrders(
    m_orders, {.done = {0}, .lost = {}, .taken = {}},
    change("destination", "desk", "shelf"), m_catalog);
  EXPECT_EQ(
    left(result), "BringObject destination=shelf object=apple; CountPeople location=hallway");
}

TEST_F(AmendSeveral, WhatSheHoldsIsOnlyLeft)
{
  const auto result = amendOrders(
    m_orders, {.done = {}, .lost = {}, .taken = {{0, "coke", "white_table"}}},
    std::nullopt, m_catalog);
  EXPECT_EQ(
    left(result), "PlaceObject destination=desk object=coke; "
    "BringObject destination=desk object=apple; CountPeople location=hallway");
  EXPECT_EQ(result.orders, m_orders);
  EXPECT_TRUE(result.changed.order.empty());
}

TEST_F(AmendSeveral, WhatSheDoesNotNeedGoesBackFirst)
{
  const auto result = amendOrders(
    m_orders, {.done = {}, .lost = {3},
      .taken = {{0, "coke", "white_table"}, {1, "apple", "white_table"}}},
    change("object", "apple", "chips"), m_catalog);
  EXPECT_EQ(
    left(result), "PlaceObject destination=white_table object=apple; "
    "PlaceObject destination=desk object=coke; BringObject destination=desk object=chips");
  EXPECT_EQ(result.pending.front().index, 3U);
  EXPECT_EQ(result.orders.back().command_id, 4U);
}

TEST_F(AmendSeveral, AChangeForNoOrderChangesNothing)
{
  const auto result = amendOrders(
    m_orders, {.done = {}, .lost = {2}, .taken = {}},
    change("object", "apple", "chips"), m_catalog);
  EXPECT_TRUE(result.changed.order.empty());
  EXPECT_EQ(result.orders, m_orders);
}
