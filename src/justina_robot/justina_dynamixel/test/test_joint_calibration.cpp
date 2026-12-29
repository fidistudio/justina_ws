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
#include <stdexcept>

#include "justina_dynamixel/joint_calibration.hpp"

using justina_dynamixel::JointCalibration;
using justina_dynamixel::toAngle;
using justina_dynamixel::toPosition;
using justina_dynamixel::validate;

namespace
{

constexpr double kRightAngle{std::numbers::pi / 2.0};
constexpr double kOneTick{std::numbers::pi / 2048.0};

// The first joint of the right arm.
constexpr JointCalibration kShoulder{
  .zero = 1950, .direction = -1, .minPosition = 826, .maxPosition = 3074, .sag = 100};

}  // namespace

TEST(JointCalibration, zeroIsTheZeroOfTheMotor)
{
  EXPECT_EQ(toPosition(kShoulder, 0.0), 1950);
  EXPECT_DOUBLE_EQ(toAngle(kShoulder, 1950), 0.0);
}

TEST(JointCalibration, directionDecidesTheSideOfTheMotor)
{
  EXPECT_EQ(toPosition({.zero = 2048, .direction = 1}, 0.5), 2048 + 326);
  EXPECT_EQ(toPosition({.zero = 2048, .direction = -1}, 0.5), 2048 - 326);
}

TEST(JointCalibration, sagGrowsWithTheAngle)
{
  EXPECT_EQ(toPosition(kShoulder, kRightAngle), 1950 - 1024 - 100);
  EXPECT_EQ(toPosition(kShoulder, -kRightAngle / 2.0), 1950 + 512 + 50);
}

TEST(JointCalibration, neverLeavesTheLimitsOfTheMotor)
{
  EXPECT_EQ(toPosition(kShoulder, 3.0), 826);
  EXPECT_EQ(toPosition(kShoulder, -3.0), 3074);
}

TEST(JointCalibration, angleIsTheInverseOfPosition)
{
  constexpr JointCalibration wide{.zero = 2048, .direction = -1, .sag = 100};
  for (const double angle : {-2.0, -kRightAngle, -0.7, -0.01, 0.0, 0.3, 1.2, kRightAngle, 2.5}) {
    EXPECT_NEAR(toAngle(wide, toPosition(wide, angle)), angle, kOneTick) << angle;
  }
}

TEST(JointCalibration, rejectsValuesThatMakeNoSense)
{
  EXPECT_NO_THROW(validate(kShoulder));
  EXPECT_THROW(validate({.direction = 0}), std::invalid_argument);
  EXPECT_THROW(validate({.minPosition = -1}), std::invalid_argument);
  EXPECT_THROW(validate({.maxPosition = 4096}), std::invalid_argument);
  EXPECT_THROW(validate({.minPosition = 3000, .maxPosition = 1000}), std::invalid_argument);
  EXPECT_THROW(validate({.zero = 500, .minPosition = 1000}), std::invalid_argument);
  EXPECT_THROW(validate({.sag = -1}), std::invalid_argument);
}
