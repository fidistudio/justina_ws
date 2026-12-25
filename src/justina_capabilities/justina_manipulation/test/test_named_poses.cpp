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

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <tuple>

#include "justina_manipulation/named_poses.hpp"

using justina_manipulation::NamedPoses;
using justina_manipulation::Side;

namespace
{

class NamedPosesTest : public ::testing::Test
{
protected:
  ~NamedPosesTest() override {std::filesystem::remove(m_file);}

  [[nodiscard]] NamedPoses load(const std::string & text) const
  {
    std::ofstream{m_file} << text;
    return NamedPoses{m_file};
  }

  std::filesystem::path m_file{std::filesystem::path{testing::TempDir()} / "test_named_poses.yaml"};
};

constexpr auto kPoses =
  R"(
ready:
  torso_controller: {torso_joint: 0.1}
  arm_left_controller: {arm_left_1_joint: 0.5}
  arm_right_controller: {arm_right_1_joint: -0.5}
  head_controller: {head_pan_joint: 0.3}
greet:
  torso_controller: {torso_joint: 0.3}
look:
  head_controller: {head_pan_joint: 0.3}
)";

}  // namespace

TEST_F(NamedPosesTest, AWholePoseMovesTheUpperBodyWithoutTheHead)
{
  const auto target = load(kPoses).find("ready", Side::Both);

  ASSERT_TRUE(target);
  EXPECT_EQ(target->group, "upper_body");
  EXPECT_EQ(target->positions.size(), 3U);
  EXPECT_DOUBLE_EQ(target->positions.at("arm_right_1_joint"), -0.5);
  EXPECT_FALSE(target->positions.contains("head_pan_joint"));
}

TEST_F(NamedPosesTest, OneSideMovesOnlyThatArm)
{
  const auto target = load(kPoses).find("ready", Side::Left);

  ASSERT_TRUE(target);
  EXPECT_EQ(target->group, "arm_left");
  EXPECT_EQ(target->positions.size(), 1U);
}

TEST_F(NamedPosesTest, APoseOfTheTorsoMovesOnlyTheTorso)
{
  const auto target = load(kPoses).find("greet", Side::Both);

  ASSERT_TRUE(target);
  EXPECT_EQ(target->group, "torso");
}

TEST_F(NamedPosesTest, FindsNothingToMove)
{
  const auto poses = load(kPoses);

  EXPECT_FALSE(poses.find("dance", Side::Both));
  EXPECT_FALSE(poses.find("greet", Side::Right));
  EXPECT_FALSE(poses.find("look", Side::Both));
}

TEST_F(NamedPosesTest, RejectsAFileItCannotUse)
{
  EXPECT_THROW(NamedPoses{"/no/such/poses.yaml"}, std::runtime_error);
  EXPECT_THROW(
    std::ignore = load("ready: {torso_controller: {torso_joint: high}}"), std::runtime_error);
  // No group of the SRDF has the torso and only one arm.
  EXPECT_THROW(
    std::ignore =
    load("half: {torso_controller: {torso_joint: 0.1}, arm_left_controller: {a: 0.0}}"),
    std::runtime_error);
}

TEST(PosesOfTheRobot, HaveThoseThatTheMissionsUse)
{
  const NamedPoses poses{POSES_FILE};

  EXPECT_EQ(poses.find("greet", Side::Both)->group, "torso");
  EXPECT_EQ(poses.find("navigate", Side::Both)->group, "upper_body");
  EXPECT_EQ(poses.find("ready", Side::Both)->group, "upper_body");
}
