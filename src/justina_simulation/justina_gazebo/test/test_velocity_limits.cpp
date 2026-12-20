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

#include "justina_gazebo/velocity_limits.hpp"

using justina_gazebo::VelocityLimits;

namespace
{

const VelocityLimits kLimits{0.02, 3.0};

}  // namespace

TEST(VelocityLimits, ZeroStaysZero)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.0), 0.0);
}

TEST(VelocityLimits, SaturatesKeepingTheSign)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(5.0), 3.0);
  EXPECT_DOUBLE_EQ(kLimits.apply(-5.0), -3.0);
}

TEST(VelocityLimits, RaisesTinyCommandsToTheMinimum)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.001), 0.02);
  EXPECT_DOUBLE_EQ(kLimits.apply(-0.001), -0.02);
}

TEST(VelocityLimits, LeavesValuesInRangeUntouched)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.5), 0.5);
}

TEST(VelocityLimits, RejectsInvalidRanges)
{
  EXPECT_THROW(VelocityLimits(-0.1, 1.0), std::invalid_argument);
  EXPECT_THROW(VelocityLimits(2.0, 1.0), std::invalid_argument);
}
