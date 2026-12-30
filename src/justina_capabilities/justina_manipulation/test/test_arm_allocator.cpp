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
using justina_manipulation::HeldObject;
using justina_manipulation::Side;

namespace
{

constexpr double kClosed{0.05};  // rad
const HeldObject kCoke{
  .id = "coke", .fingerAngle = 0.25, .opening = 0.4,
  .box = {Eigen::Isometry3d::Identity(), Eigen::Vector3d{0.065, 0.065, 0.12}}};

/// Whether the allocator says so while the fingers stay at that angle.
[[nodiscard]] bool isGone(ArmAllocator & allocator, double fingerAngle)
{
  for (int i = 0; i < 10; ++i) {
    if (allocator.checkFingers(Side::Left, fingerAngle, kClosed)) {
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
  allocator.hold(Side::Left, kCoke);

  ASSERT_TRUE(allocator.held(Side::Left));
  EXPECT_EQ(allocator.held(Side::Left)->id, "coke");
  EXPECT_EQ(allocator.freeArms(Side::Both, 0.2), std::vector{Side::Right});
  EXPECT_TRUE(allocator.freeArms(Side::Left, 0.2).empty());
}

TEST(ArmAllocator, OffersAnArmThatLetTheObjectGo)
{
  ArmAllocator allocator;
  allocator.hold(Side::Left, kCoke);
  allocator.release(Side::Left);

  EXPECT_FALSE(allocator.held(Side::Left));
  EXPECT_EQ(allocator.freeArms(Side::Left, 0.2), std::vector{Side::Left});
}

TEST(ArmAllocator, KeepsABagWithTheFingersClosed)
{
  ArmAllocator allocator;
  auto bag = kCoke;
  bag.isHanging = true;
  allocator.hold(Side::Left, bag);

  EXPECT_FALSE(isGone(allocator, 0.0));
}

TEST(ArmAllocator, NoticesThatTheObjectIsGone)
{
  ArmAllocator allocator;
  EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.0, kClosed));  // it held nothing

  allocator.hold(Side::Left, kCoke);
  EXPECT_FALSE(isGone(allocator, 0.2));  // they press a soft object
  EXPECT_TRUE(isGone(allocator, 0.01));  // closed: it fell
  EXPECT_FALSE(allocator.held(Side::Left));

  allocator.hold(Side::Left, kCoke);
  EXPECT_TRUE(isGone(allocator, 0.6));  // opened: somebody took it
}

TEST(ArmAllocator, DoesNotTrustASingleReading)
{
  ArmAllocator allocator;
  allocator.hold(Side::Left, kCoke);

  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.01, kClosed));
    EXPECT_FALSE(allocator.checkFingers(Side::Left, 0.25, kClosed));
  }
}
