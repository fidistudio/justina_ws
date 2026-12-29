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

#include "justina_manipulation/grasp_planner.hpp"

using Eigen::Vector3d;
using justina_manipulation::Box;
using justina_manipulation::Grasp;
using justina_manipulation::planGrasps;
using justina_manipulation::planPlacements;

namespace
{

constexpr double kTable{0.75};
const Vector3d kShoulder{0.0, 0.22, 0.85};

/// A box of that size on the table, in front of the robot.
[[nodiscard]] Box onTheTable(const Vector3d & size)
{
  Box box{.pose = Eigen::Isometry3d::Identity(), .size = size};
  box.pose.translation() = Vector3d{0.5, 0.1, kTable + 0.5 * size.z()};
  return box;
}

[[nodiscard]] bool isFromAbove(const Grasp & grasp) {return grasp.approach.z() < -0.99;}

}  // namespace

TEST(GraspPlanner, TakesWhatStandsUpFromTheFront)
{
  const auto grasps = planGrasps(onTheTable({0.065, 0.065, 0.12}), kShoulder);

  ASSERT_FALSE(grasps.empty());
  for (const auto & grasp : grasps) {
    EXPECT_NEAR(grasp.approach.z(), 0.0, 1e-9);  // level, or it would end tilted
  }
  // Straight away from the shoulder, which is behind and to the left.
  EXPECT_GT(grasps.front().approach.x(), 0.9);
  EXPECT_LT(grasps.front().approach.y(), 0.0);
}

TEST(GraspPlanner, TakesWhatIsLowFromAbove)
{
  const auto grasps = planGrasps(onTheTable({0.15, 0.05, 0.04}), kShoulder);

  ASSERT_FALSE(grasps.empty());
  EXPECT_TRUE(isFromAbove(grasps.front()));
  // The fingers close on the narrow side.
  EXPECT_NEAR(std::abs(grasps.front().frame.linear().col(1).y()), 1.0, 1e-9);
}

TEST(GraspPlanner, OpensMoreThanTheObject)
{
  const auto narrow = planGrasps(onTheTable({0.04, 0.04, 0.12}), kShoulder);
  const auto wide = planGrasps(onTheTable({0.08, 0.08, 0.12}), kShoulder);

  ASSERT_FALSE(narrow.empty());
  ASSERT_FALSE(wide.empty());
  EXPECT_GT(narrow.front().opening, 0.0);
  EXPECT_GT(wide.front().opening, narrow.front().opening);
}

TEST(GraspPlanner, HasNoGraspForWhatDoesNotFit)
{
  EXPECT_TRUE(planGrasps(onTheTable({0.3, 0.3, 0.3}), kShoulder).empty());
}

TEST(GraspPlanner, FollowsTheConfiguration)
{
  const Box can = onTheTable({0.065, 0.065, 0.12});
  EXPECT_TRUE(planGrasps(can, kShoulder, {.maxWidth = 0.05}).empty());
  EXPECT_TRUE(isFromAbove(planGrasps(can, kShoulder, {.tallHeight = 0.15}).front()));
  EXPECT_GT(
    planGrasps(can, kShoulder, {.fingerRoom = 0.04}).front().opening,
    planGrasps(can, kShoulder).front().opening);
}

TEST(GraspPlanner, MakesRightHandedFramesOverTheTable)
{
  for (const auto & grasp : planGrasps(onTheTable({0.08, 0.08, 0.09}), kShoulder)) {
    EXPECT_NEAR(grasp.frame.linear().determinant(), 1.0, 1e-9);
    EXPECT_TRUE(grasp.frame.linear().col(2).isApprox(-grasp.approach));
    EXPECT_GT(grasp.frame.translation().z(), kTable);
  }
}

TEST(GraspPlanner, LeavesUprightWhatItTook)
{
  for (const Vector3d & size : {Vector3d{0.065, 0.065, 0.12}, Vector3d{0.15, 0.05, 0.04}}) {
    const Box box = onTheTable(size);
    const Vector3d spot{0.45, 0.3, 0.70};
    for (const Grasp & grasp : planGrasps(box, kShoulder)) {
      const Box held{grasp.frame.inverse() * box.pose, box.size};
      const auto placements = planPlacements(held, grasp.opening, spot, kShoulder, 0.005);

      ASSERT_FALSE(placements.empty());
      for (const Grasp & placement : placements) {
        const Eigen::Isometry3d object = placement.frame * held.pose;
        EXPECT_NEAR(object.linear()(2, 2), 1.0, 1e-9);
        EXPECT_NEAR(object.translation().x(), spot.x(), 1e-9);
        EXPECT_NEAR(object.translation().y(), spot.y(), 1e-9);
        EXPECT_NEAR(object.translation().z() - 0.5 * size.z(), spot.z(), 0.01);
        EXPECT_NEAR(placement.approach.z(), grasp.approach.z(), 1e-9);
        EXPECT_TRUE(placement.approach.isApprox(-placement.frame.linear().col(2)));
      }
      if (!isFromAbove(grasp)) {
        EXPECT_GT(placements.front().approach.x(), 0.0);  // away from the robot
      }
    }
  }
}
