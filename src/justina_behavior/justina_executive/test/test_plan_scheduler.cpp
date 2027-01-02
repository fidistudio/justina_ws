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

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "justina_executive/plan_scheduler.hpp"

using justina_executive::PendingTask;
using justina_executive::Point;
using justina_executive::Route;
using justina_executive::schedule;
using justina_executive::Stop;

namespace
{

/// She starts at the origin. Nobody knows where the attic is.
const std::map<std::string, Point> kPlaces{
  {"table", {2.0, 0.0}}, {"hallway", {4.0, 0.0}}, {"desk", {6.0, 0.0}}, {"shelf", {0.0, 5.0}}};

/// A Task of an order with what it takes, or whom it guides, and its places.
struct Said
{
  std::uint32_t order;
  std::string task;
  std::string object;
  std::string from;
  std::string to;
};

[[nodiscard]] Stop stopAt(const std::string & place)
{
  const auto found = kPlaces.find(place);
  return {place, found == kPlaces.end() ? std::nullopt : std::optional{found->second}};
}

[[nodiscard]] std::vector<PendingTask> planOf(
  const std::vector<Said> & orders, Point start = {0.0, 0.0},
  std::optional<std::size_t> first = std::nullopt)
{
  std::vector<PendingTask> plan;
  std::vector<Route> routes;
  for (const auto & said : orders) {
    justina_interfaces::msg::PlannedTask task;
    task.command_id = said.order;
    task.task = said.task;
    const std::vector<std::pair<std::string, std::string>> args{
      {said.task == "GuidePerson" ? "person" : "object", said.object},
      {"source", said.from}, {"destination", said.to}};
    for (const auto & [key, value] : args) {
      if (!value.empty()) {
        auto & arg = task.args.emplace_back();
        arg.key = key;
        arg.value = value;
      }
    }
    plan.push_back({task, plan.size()});
    routes.push_back({stopAt(said.from), stopAt(said.to.empty() ? said.from : said.to)});
  }
  return schedule(plan, routes, {.start = start, .home = {0.0, 0.0}}, first);
}

/// What she does, such as "1 BringObject coke".
[[nodiscard]] std::vector<std::string> scheduled(
  const std::vector<Said> & orders, Point start = {0.0, 0.0},
  std::optional<std::size_t> first = std::nullopt)
{
  std::vector<std::string> steps;
  for (const auto & [task, index, metres] : planOf(orders, start, first)) {
    auto & step = steps.emplace_back(std::to_string(task.command_id) + ' ' + task.task);
    if (!task.args.empty() && task.args.front().key != "source") {
      step += ' ' + task.args.front().value;
    }
  }
  return steps;
}

using Steps = std::vector<std::string>;

TEST(PlanScheduler, DoesAnotherOrderBetweenTakingAndLeaving)
{
  EXPECT_EQ(
    scheduled(
      {{1, "BringObject", "coke", "table", "desk"}, {2, "CountPeople", "", "hallway", ""}}),
    (Steps{"1 PickObject coke", "2 CountPeople", "1 PlaceObject coke"}));
}

TEST(PlanScheduler, TakesTwoObjectsAtOnceButNotThree)
{
  EXPECT_EQ(
    scheduled(
      {{1, "BringObject", "coke", "table", "desk"},
        {2, "BringObject", "apple", "hallway", "desk"}}),
    (Steps{"1 PickObject coke", "2 PickObject apple", "1 PlaceObject coke",
      "2 PlaceObject apple"}));

  std::size_t held{0};
  for (const auto & step : scheduled(
      {{1, "BringObject", "coke", "table", "desk"}, {2, "BringObject", "apple", "hallway", "desk"},
        {3, "BringObject", "chips", "hallway", "shelf"}}))
  {
    held += step.find("Pick") != std::string::npos ? 1 : 0;
    held -= step.find("Place") != std::string::npos ? 1 : 0;
    EXPECT_LE(held, 2U);
  }
}

TEST(PlanScheduler, ABringObjectWithNothingInBetweenIsStillOne)
{
  EXPECT_EQ(
    scheduled({{1, "BringObject", "coke", "table", "desk"}}), (Steps{"1 BringObject coke"}));
}

TEST(PlanScheduler, DoesNotGuideWithAnObjectInTheHand)
{
  // On the way, but she needs the hand, and somebody who waits for her.
  const auto steps = scheduled(
    {{1, "BringObject", "coke", "table", "desk"}, {2, "GuidePerson", "Jane", "hallway", "desk"}});
  EXPECT_EQ(steps.size(), 2U);
}

TEST(PlanScheduler, KeepsTheOrderOfWhatDependsOnEachOther)
{
  // To count what is on the table after taking one is not the same.
  EXPECT_EQ(
    scheduled(
      {{1, "GoTo", "", "desk", ""}, {1, "CountObjects", "", "table", ""},
        {2, "BringObject", "coke", "table", "shelf"}}),
    (Steps{"1 GoTo", "1 CountObjects", "2 BringObject coke"}));
  // The same object, wherever it is.
  EXPECT_EQ(
    scheduled({{1, "FindObject", "coke", "desk", ""}, {2, "PickObject", "coke", "table", ""}}),
    (Steps{"1 FindObject coke", "2 PickObject coke"}));
}

TEST(PlanScheduler, TakesTheShortestWay)
{
  // To go back to the table would be 8 m more.
  EXPECT_EQ(
    scheduled(
      {{1, "GoTo", "", "shelf", ""}, {2, "GoTo", "", "table", ""}, {3, "GoTo", "", "shelf", ""},
        {3, "GoTo", "", "table", ""}}),
    (Steps{"1 GoTo", "3 GoTo", "2 GoTo", "3 GoTo"}));
}

TEST(PlanScheduler, WithoutPlacesTheyStayAsTheyWereSaid)
{
  EXPECT_EQ(
    scheduled({{1, "GoTo", "", "attic", ""}, {1, "GoTo", "", "attic", ""},
      {2, "GoTo", "", "attic", ""}}),
    (Steps{"1 GoTo", "1 GoTo", "2 GoTo"}));
}

TEST(PlanScheduler, WithTooManyTasksTheyStayAsTheyWereSaid)
{
  const std::vector<Said> orders(13, {1, "GoTo", "", "desk", ""});
  EXPECT_EQ(scheduled(orders).size(), 13U);
}

TEST(PlanScheduler, LeavesFirstWhatIsNearHer)
{
  const std::vector<Said> orders{{1, "GoTo", "", "table", ""}, {2, "GoTo", "", "desk", ""}};
  EXPECT_EQ(planOf(orders, {7.0, 0.0}).front().index, 1U);
  EXPECT_EQ(planOf(orders, {7.0, 0.0}, 0).front().index, 0U);  // but that one cannot wait
}

TEST(PlanScheduler, WhatSheHoldsTakesAHand)
{
  EXPECT_EQ(
    scheduled(
      {{1, "PlaceObject", "coke", "", "desk"}, {2, "PlaceObject", "water", "", "desk"},
        {3, "BringObject", "apple", "table", "shelf"}}),
    (Steps{"1 PlaceObject coke", "2 PlaceObject water", "3 BringObject apple"}));
}

TEST(PlanScheduler, TellsHowFarItIsToFinishAndComeBack)
{
  const auto plan = planOf(
    {{1, "BringObject", "coke", "table", "desk"}, {2, "CountPeople", "", "hallway", ""}});
  ASSERT_EQ(plan.size(), 3U);
  EXPECT_DOUBLE_EQ(plan[0].metres, 12.0);  // table, desk and home
  EXPECT_DOUBLE_EQ(plan[1].metres, 6.0);
  EXPECT_DOUBLE_EQ(plan[2].metres, 8.0);
  EXPECT_EQ(plan[0].index, plan[2].index);
}

}  // namespace
