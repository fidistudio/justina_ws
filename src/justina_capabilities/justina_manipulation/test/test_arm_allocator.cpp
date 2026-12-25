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

#include <vector>

#include "justina_manipulation/arm_allocator.hpp"

using justina_manipulation::ArmAllocator;
using justina_manipulation::Side;

namespace
{

/// Whether the allocator says so while the fingers stay at that angle.
[[nodiscard]] bool isGone(ArmAllocator & allocator, double fingerAngle)
{
  for (int i = 0; i < 10; ++i) {
    if (allocator.checkFingers(Side::Left, fingerAngle)) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(ArmAllocator, PrefersTheArmOnTheSideOfTheObject)
{
  const ArmAllocator allocator;

  EXPECT_EQ(allocator.freeArms(Side::Both, 0.2), (std::vector{Side::Left, Side::Right}));
  EXPECT_EQ(allocator.freeArms(Side::Both, -0.2), (std::vector{Side::Right, Side::Left}));
  EXPECT_EQ(allocator.freeArms(Side::Right, 0.2), std::vector{Side::Right});
}

TEST(ArmAllocator, DoesNotOfferAnArmThatHoldsSomething)
{
  ArmAllocator allocator;
  allocator.hold(Side::Left, "coke", 0.25);

  EXPECT_EQ(allocator.holding(Side::Left), "coke");
  EXPECT_EQ(allocator.freeArms(Side::Both, 0.2), std::vector{Side::Right});
  EXPECT_TRUE(allocator.freeArms(Side::Left, 0.2).empty());
}

TEST(ArmAllocator, NoticesThatTheObjectIsGone)
{
  ArmAllocator allocator;
  EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.0));  // it held nothing

  allocator.hold(Side::Left, "coke", 0.25);
  EXPECT_FALSE(isGone(allocator, 0.2));  // they press a soft object
  EXPECT_TRUE(isGone(allocator, 0.01));  // closed: it fell
  EXPECT_EQ(allocator.holding(Side::Left), "");

  allocator.hold(Side::Left, "coke", 0.25);
  EXPECT_TRUE(isGone(allocator, 0.6));  // opened: somebody took it
}

TEST(ArmAllocator, DoesNotTrustASingleReading)
{
  ArmAllocator allocator;
  allocator.hold(Side::Left, "coke", 0.25);

  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.01));
    EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.25));
  }
}
