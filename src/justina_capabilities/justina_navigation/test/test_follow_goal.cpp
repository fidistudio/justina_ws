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

#include <numbers>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

#include "justina_interfaces/msg/person_array.hpp"
#include "justina_navigation/follow_goal.hpp"
#include "justina_navigation/target_tracker.hpp"

using justina_interfaces::msg::PersonArray;
using justina_navigation::FollowGoal;
using justina_navigation::goalAtTheEnd;
using justina_navigation::goalBehind;
using justina_navigation::isFar;
using justina_navigation::Position;
using justina_navigation::TargetTracker;
using justina_navigation::Trail;

namespace
{

struct Seen
{
  std::uint32_t track;
  Position position;
  std::string name{};
};

[[nodiscard]] PersonArray imageOf(std::initializer_list<Seen> people, int second = 0)
{
  PersonArray image;
  image.header.stamp.sec = second;
  for (const auto & seen : people) {
    auto & person = image.people.emplace_back();
    person.track_id = seen.track;
    person.person_id = seen.name;
    person.pose.pose.position.x = seen.position.x;
    person.pose.pose.position.y = seen.position.y;
  }
  return image;
}

void expectNear(const Position & position, double x, double y)
{
  EXPECT_NEAR(position.x, x, 0.01);
  EXPECT_NEAR(position.y, y, 0.01);
}

/// Along x and then, from (3, 0), along y.
[[nodiscard]] Trail aroundTheCorner(double y)
{
  Trail trail;
  for (int i = 0; i <= 30; ++i) {
    trail.push_back({0.1 * i, 0.0});
  }
  for (int i = 1; 0.1 * i <= y + 0.01; ++i) {
    trail.push_back({3.0, 0.1 * i});
  }
  return trail;
}

constexpr double kHalfPi{std::numbers::pi / 2.0};

}  // namespace

TEST(TargetTracker, WithoutANameFollowsTheClosestPerson)
{
  TargetTracker tracker{"", 3.0};
  EXPECT_FALSE(tracker.update(PersonArray{}));
  EXPECT_FALSE(tracker.hasTarget());
  EXPECT_TRUE(tracker.update(imageOf({{4, {1.0, 0.0}}, {5, {2.0, 0.0}}})));
  EXPECT_EQ(tracker.personId(), "4");
  // The other one is closer to the robot now, but is not the person.
  EXPECT_TRUE(tracker.update(imageOf({{5, {1.0, 0.5}}, {4, {1.5, 0.0}}})));
  expectNear(tracker.trail().back(), 1.5, 0.0);
}

TEST(TargetTracker, WaitsForThePersonOfTheGoal)
{
  TargetTracker byTrack{"7", 3.0};
  EXPECT_FALSE(byTrack.update(imageOf({{4, {1.0, 0.0}}})));
  EXPECT_TRUE(byTrack.update(imageOf({{4, {1.0, 0.0}}, {7, {3.0, 0.0}}})));
  expectNear(byTrack.trail().back(), 3.0, 0.0);

  TargetTracker byName{"alex", 3.0};
  EXPECT_FALSE(byName.update(imageOf({{4, {1.0, 0.0}, "jane"}})));
  EXPECT_TRUE(byName.update(imageOf({{4, {1.0, 0.0}, "jane"}, {8, {3.0, 0.0}, "alex"}})));
  EXPECT_EQ(byName.personId(), "alex");
}

TEST(TargetTracker, FindsThePersonAgainWithAnotherNumber)
{
  TargetTracker tracker{"", 3.0};
  ASSERT_TRUE(tracker.update(imageOf({{1, {2.0, 0.0}}})));
  EXPECT_FALSE(tracker.update(imageOf({{2, {4.0, 0.0}}}, 1))) << "nobody walks that fast";
  EXPECT_FALSE(tracker.update(imageOf({{2, {5.5, 0.0}}}, 60))) << "too far to be the same person";
  EXPECT_TRUE(tracker.update(imageOf({{3, {4.2, 0.0}}, {4, {2.8, 0.0}}}, 2)));
  EXPECT_EQ(tracker.personId(), "4");
}

TEST(TargetTracker, NeverTakesSomebodyElseForThePerson)
{
  TargetTracker tracker{"", 3.0};
  ASSERT_TRUE(tracker.update(imageOf({{1, {2.0, 0.0}}, {2, {2.5, 0.0}}})));
  EXPECT_FALSE(tracker.update(imageOf({{2, {2.0, 0.0}}})));
  EXPECT_TRUE(tracker.update(imageOf({{2, {2.0, 0.0}}, {1, {2.0, 1.0}}})));
}

TEST(TargetTracker, TheTrailEndsWhereThePersonIs)
{
  TargetTracker tracker{"", 3.0};
  for (int i = 0; i <= 100; ++i) {
    ASSERT_TRUE(tracker.update(imageOf({{1, {0.02 * i, 0.0}}})));
    expectNear(tracker.trail().back(), 0.02 * i, 0.0);
  }
  EXPECT_LT(tracker.trail().size(), 25U) << "a person who hardly moves must not fill it";
}

TEST(TargetTracker, TheTrailHasNoGaps)
{
  TargetTracker tracker{"", 3.0};
  ASSERT_TRUE(tracker.update(imageOf({{1, {0.0, 0.0}}})));
  ASSERT_TRUE(tracker.update(imageOf({{1, {1.0, 0.0}}})));
  ASSERT_EQ(tracker.trail().size(), 11U);
  expectNear(tracker.trail()[4], 0.4, 0.0);
}

TEST(FollowGoal, IsOnTheWayOfThePerson)
{
  // Straight to the person, the robot would cut the corner.
  const auto goal = goalBehind(aroundTheCorner(2.0), {0.0, 0.0}, 1.0);
  expectNear(goal.position, 3.0, 1.0);
  EXPECT_NEAR(goal.yaw, kHalfPi, 0.01);
}

TEST(FollowGoal, IsInBetweenIfThePersonWasStillOrComesCloser)
{
  expectNear(goalBehind({{3.0, 0.0}}, {0.0, 0.0}, 1.0).position, 2.0, 0.0);
  // From (5, 0) to (3, 0): behind the person there is no place for the robot.
  const auto goal = goalBehind({{5.0, 0.0}, {4.0, 0.0}, {3.0, 0.0}}, {0.0, 0.0}, 1.0);
  expectNear(goal.position, 2.0, 0.0);
  EXPECT_NEAR(goal.yaw, 0.0, 0.01);
}

TEST(FollowGoal, OnlyTurnsWhenThePersonIsClose)
{
  const auto goal = goalBehind({{1.0, 0.0}, {1.0, 0.7}}, {1.0, 0.0}, 1.0);
  expectNear(goal.position, 1.0, 0.0);
  EXPECT_NEAR(goal.yaw, kHalfPi, 0.01);
}

TEST(FollowGoal, OutOfSightGoesToTheEndLookingAhead)
{
  const auto goal = goalAtTheEnd(aroundTheCorner(1.0), {0.0, 0.0});
  expectNear(goal.position, 3.0, 1.0);
  EXPECT_NEAR(goal.yaw, kHalfPi, 0.01);
  EXPECT_NEAR(goalAtTheEnd({{0.0, 2.0}}, {0.0, 0.0}).yaw, kHalfPi, 0.01) << "from the robot";
}

TEST(FollowGoal, SmallChangesDoNotCount)
{
  const FollowGoal goal{{1.0, 1.0}, 3.1};
  EXPECT_FALSE(isFar(goal, {{1.1, 1.0}, -3.1}, 0.2, 0.35)) << "-3.1 and 3.1 are almost the same";
  EXPECT_TRUE(isFar(goal, {{1.3, 1.0}, 3.1}, 0.2, 0.35));
  EXPECT_TRUE(isFar(goal, {{1.0, 1.0}, 2.5}, 0.2, 0.35));
}
