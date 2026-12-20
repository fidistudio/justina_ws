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

#include <stdexcept>

#include "justina_navigation/speed_limit_policy.hpp"

using justina_navigation::SpeedLimitPolicy;

namespace
{

const SpeedLimitPolicy kPolicy{{0.0, 0.15, 0.30}, {100.0, 60.0, 35.0}, 70.0};

}  // namespace

TEST(SpeedLimitPolicy, ReturnsTheSpeedAtEachPoint)
{
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.0, false), 100.0);
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.15, false), 60.0);
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.30, false), 35.0);
}

TEST(SpeedLimitPolicy, InterpolatesBetweenPoints)
{
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.075, false), 80.0);
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.225, false), 47.5);
}

TEST(SpeedLimitPolicy, HoldsTheEndsOutsideTheCurve)
{
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(-0.005, false), 100.0);
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(1.0, false), 35.0);
}

TEST(SpeedLimitPolicy, SlowsDownWhileCarrying)
{
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.0, true), 70.0);
  EXPECT_DOUBLE_EQ(kPolicy.speedPercent(0.30, true), 24.5);
}

TEST(SpeedLimitPolicy, RejectsInvalidCurves)
{
  EXPECT_THROW(SpeedLimitPolicy({}, {}, 70.0), std::invalid_argument);
  EXPECT_THROW(SpeedLimitPolicy({0.0, 0.1}, {100.0}, 70.0), std::invalid_argument);
  EXPECT_THROW(SpeedLimitPolicy({0.1, 0.1}, {100.0, 50.0}, 70.0), std::invalid_argument);
  EXPECT_THROW(SpeedLimitPolicy({0.0, 0.1}, {100.0, 0.0}, 70.0), std::invalid_argument);
  EXPECT_THROW(SpeedLimitPolicy({0.0}, {100.0}, 120.0), std::invalid_argument);
}
