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
#include <stdexcept>

#include "justina_navigation/base_follower.hpp"

using justina_navigation::BaseFollower;
using justina_navigation::Pose2d;

namespace
{

const BaseFollower kFollower{
  {.speed = 0.1, .turningSpeed = 0.3, .distanceTolerance = 0.01, .turnTolerance = 0.03}};

}  // namespace

TEST(BaseFollower, GoesSidewaysWithoutTurning)
{
  const auto velocity = kFollower.velocityTo({}, {.y = 0.2});
  EXPECT_NEAR(velocity.x, 0.0, 1e-9);
  EXPECT_NEAR(velocity.y, 0.1, 1e-9);
  EXPECT_DOUBLE_EQ(velocity.yaw, 0.0);
}

TEST(BaseFollower, SeesTheTargetFromTheRobot)
{
  // The robot looks to +y, so what is at +x is on its right.
  const auto velocity = kFollower.velocityTo({.yaw = M_PI_2}, {.x = 0.2, .yaw = M_PI_2});
  EXPECT_NEAR(velocity.x, 0.0, 1e-9);
  EXPECT_NEAR(velocity.y, -0.1, 1e-9);
}

TEST(BaseFollower, SlowsDownToStop)
{
  const double far = kFollower.velocityTo({}, {.x = 0.2}).x;
  const double near = kFollower.velocityTo({}, {.x = 0.02}).x;
  EXPECT_DOUBLE_EQ(far, 0.1);
  EXPECT_LT(near, far);
  EXPECT_GT(near, 0.02);  // the slowest that the Robotino goes
}

TEST(BaseFollower, TurnsTheShortWay)
{
  const Pose2d robot{.yaw = M_PI - 0.1};
  const Pose2d target{.yaw = -M_PI + 0.1};
  EXPECT_NEAR(turnBetween(robot, target), 0.2, 1e-9);
  EXPECT_GT(kFollower.velocityTo(robot, target).yaw, 0.0);
}

TEST(BaseFollower, IsThereWithBothTolerances)
{
  EXPECT_TRUE(kFollower.isThere({}, {.x = 0.009, .yaw = 0.02}));
  EXPECT_FALSE(kFollower.isThere({}, {.x = 0.011}));
  EXPECT_FALSE(kFollower.isThere({}, {.yaw = 0.04}));
}

TEST(BaseFollower, RejectsLimitsThatWouldNotMove)
{
  EXPECT_THROW(
    BaseFollower({.speed = 0.0, .turningSpeed = 0.3, .distanceTolerance = 0.01,
      .turnTolerance = 0.03}),
    std::invalid_argument);
}
