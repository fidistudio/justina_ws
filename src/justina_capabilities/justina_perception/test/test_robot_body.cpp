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

#include "justina_perception/robot_body.hpp"

using justina_perception::makeLinkBoxes;

TEST(RobotBody, MakesOneBoxPerLinkWithCollision)
{
  const auto boxes = makeLinkBoxes(
    R"(<robot name="test">
      <link name="frame_only"/>
      <joint name="fixed" type="fixed"><parent link="frame_only"/><child link="body"/></joint>
      <link name="body">
        <collision>
          <origin xyz="0 0 1" rpy="0 1.5707963 0"/>
          <geometry><cylinder radius="0.1" length="1.0"/></geometry>
        </collision>
        <collision><geometry><sphere radius="0.3"/></geometry></collision>
      </link>
    </robot>)",
    0.05);

  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_EQ(boxes.front().link, "body");
  // The cylinder lies along X at z = 1; the sphere sets the rest.
  EXPECT_TRUE(boxes.front().box.min().isApprox(Eigen::Vector3f{-0.55F, -0.35F, -0.35F}, 1e-4F));
  EXPECT_TRUE(boxes.front().box.max().isApprox(Eigen::Vector3f{0.55F, 0.35F, 1.15F}, 1e-4F));
}

TEST(RobotBody, RejectsWhatItCannotRead)
{
  EXPECT_THROW((void)makeLinkBoxes("not a robot", 0.0), std::runtime_error);
  EXPECT_THROW(
    (void)makeLinkBoxes(
      R"(<robot name="test"><link name="body"><collision><geometry>
        <mesh filename="file:///missing.stl"/>
      </geometry></collision></link></robot>)",
    0.0), std::runtime_error);
}
