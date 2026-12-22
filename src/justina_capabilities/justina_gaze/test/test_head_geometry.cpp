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

#include "justina_gaze/head_geometry.hpp"

using justina_gaze::HeadLimits;
using justina_gaze::lookAt;
using justina_gaze::Vector3;

namespace
{

constexpr double kCameraHeight{0.1};

/// Distance from target to the optical axis of the camera at these angles.
double missDistance(const Vector3 & target, const justina_gaze::PanTilt & angles)
{
  const double forward = target.x * std::cos(angles.pan) + target.y * std::sin(angles.pan);
  return std::abs(
    -forward * std::sin(angles.tilt) + target.z * std::cos(angles.tilt) - kCameraHeight);
}

}  // namespace

TEST(LookAt, LooksStraightAtThePointInFrontOfTheCamera)
{
  const auto angles = lookAt({2.0, 0.0, kCameraHeight}, kCameraHeight);
  ASSERT_TRUE(angles);
  EXPECT_NEAR(angles->pan, 0.0, 1e-9);
  EXPECT_NEAR(angles->tilt, 0.0, 1e-9);
}

TEST(LookAt, PansLeftAndTiltsDown)
{
  const auto angles = lookAt({1.0, 1.0, -1.0}, kCameraHeight);
  ASSERT_TRUE(angles);
  EXPECT_NEAR(angles->pan, M_PI_4, 1e-9);
  EXPECT_LT(angles->tilt, 0.0);
}

TEST(LookAt, PutsTheTargetOnTheOpticalAxis)
{
  for (const Vector3 target : {Vector3{1.5, 0.0, -1.2}, {0.6, -0.8, 0.4}, {0.3, 0.1, -0.2}}) {
    const auto angles = lookAt(target, kCameraHeight);
    ASSERT_TRUE(angles);
    EXPECT_NEAR(missDistance(target, *angles), 0.0, 1e-9);
  }
}

TEST(LookAt, RefusesPointsRightAboveOrBelow)
{
  EXPECT_FALSE(lookAt({0.0, 0.0, -1.0}, kCameraHeight));
  EXPECT_FALSE(lookAt({0.1, 0.1, 1.0}, kCameraHeight));
}

TEST(HeadLimits, ClampsEachJoint)
{
  const HeadLimits limits{.lower = {-1.5, -0.9}, .upper = {1.5, 0.5}};
  const auto angles = limits.clamp({2.0, -0.4});
  EXPECT_DOUBLE_EQ(angles.pan, 1.5);
  EXPECT_DOUBLE_EQ(angles.tilt, -0.4);
}
