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

#include "justina_bt_nodes/detect_objects_action.hpp"
#include "justina_bt_nodes/face_object.hpp"
#include "justina_bt_nodes/face_point.hpp"
#include "justina_bt_nodes/gaze_action.hpp"
#include "justina_bt_nodes/has_word.hpp"
#include "justina_bt_nodes/interpret_action.hpp"
#include "justina_bt_nodes/listen_action.hpp"
#include "justina_bt_nodes/move_to_named_pose_action.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"
#include "justina_bt_nodes/perceive_people_action.hpp"
#include "justina_bt_nodes/perceive_placement_action.hpp"
#include "justina_bt_nodes/pick_action.hpp"
#include "justina_bt_nodes/say_action.hpp"
#include "justina_bt_nodes/update_object.hpp"

using justina_bt_nodes::gazeModeFromString;
using justina_bt_nodes::listenModeFromString;
using justina_bt_nodes::parseSlots;
using justina_bt_nodes::pointBeside;
using justina_bt_nodes::poseFacing;
using justina_bt_nodes::poseTowards;

TEST(ParseSlots, ReadsEveryPair)
{
  const auto slots = parseSlots("location=kitchen;name=Ana");
  ASSERT_TRUE(slots);
  ASSERT_EQ(slots->size(), 2U);
  EXPECT_EQ((*slots)[0].key, "location");
  EXPECT_EQ((*slots)[0].value, "kitchen");
  EXPECT_EQ((*slots)[1].key, "name");
  EXPECT_EQ((*slots)[1].value, "Ana");
}

TEST(ParseSlots, AcceptsNoSlotsAndEmptyValues)
{
  EXPECT_TRUE(parseSlots("")->empty());
  EXPECT_EQ(parseSlots("answer=")->front().value, "");
}

TEST(ParseSlots, SaysIdsAsWords)
{
  EXPECT_EQ(parseSlots("object=orange_juice")->front().value, "orange juice");
}

TEST(ParseSlots, RejectsPairsWithoutKey)
{
  EXPECT_FALSE(parseSlots("kitchen"));
  EXPECT_FALSE(parseSlots("=kitchen"));
  EXPECT_FALSE(parseSlots("location=kitchen;name"));
}

TEST(ConvertPose, ReadsXYAndYawInTheMapFrame)
{
  const auto pose =
    BT::convertFromString<geometry_msgs::msg::PoseStamped>("2.0;-1.5;1.5707963267948966");
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(pose.pose.position.y, -1.5);
  EXPECT_NEAR(pose.pose.orientation.z, std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(pose.pose.orientation.w, std::sqrt(0.5), 1e-12);
}

TEST(ConvertPose, RejectsAnythingButThreeNumbers)
{
  EXPECT_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>("1.0;2.0"), BT::RuntimeError);
  EXPECT_ANY_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>("a;b;c"));
}

/// Looks towards -y, so its left is +x.
class PoseFacing : public testing::Test
{
protected:
  [[nodiscard]] geometry_msgs::msg::PoseStamped faceObjectAt(double x) const
  {
    geometry_msgs::msg::Point object;
    object.x = x;
    object.y = -2.0;
    return poseFacing(object, m_place);
  }

  geometry_msgs::msg::PoseStamped m_place{
    BT::convertFromString<geometry_msgs::msg::PoseStamped>("1.0;-1.5;-1.5707963267948966")};
};

TEST_F(PoseFacing, StaysIfTheObjectIsInFrontOfAnArm)
{
  EXPECT_NEAR(faceObjectAt(1.15).pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(faceObjectAt(0.85).pose.position.x, 1.0, 1e-9);
}

TEST_F(PoseFacing, MovesSidewaysToAnObjectFartherThanTheShoulder)
{
  const auto pose = faceObjectAt(1.62);
  EXPECT_NEAR(pose.pose.position.x, 1.4, 1e-9);
  EXPECT_NEAR(pose.pose.position.y, -1.5, 1e-9);
  EXPECT_EQ(pose.pose.orientation, m_place.pose.orientation);
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_NEAR(faceObjectAt(0.38).pose.position.x, 0.6, 1e-9);
}

TEST_F(PoseFacing, MovesAwayFromAnObjectInTheMiddle)
{
  EXPECT_NEAR(faceObjectAt(1.02).pose.position.x, 0.92, 1e-9);
}

TEST_F(PoseFacing, PutsThePlaceInFrontOfTheArmThatHoldsTheObject)
{
  geometry_msgs::msg::Point spot;
  spot.x = 1.0;
  spot.y = -2.0;
  // Looking to -y, the left arm is on the side of +x.
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm").pose.position.x, 0.9, 1e-9);
  EXPECT_NEAR(poseFacing(spot, m_place, "right_arm").pose.position.x, 1.1, 1e-9);
  spot.x = 1.15;
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm").pose.position.x, 1.0, 1e-9);
}

TEST_F(PoseFacing, KeepsItsDistanceToTheObject)
{
  geometry_msgs::msg::Point spot;
  spot.x = 1.15;
  spot.y = -1.9;
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm", 0.52).pose.position.y, -1.38, 1e-9);
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm", 0.52).pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm", 0.35).pose.position.y, -1.55, 1e-9);
  // It never comes much closer than the place.
  EXPECT_NEAR(poseFacing(spot, m_place, "left_arm", 0.1).pose.position.y, -1.58, 1e-9);
}

TEST_F(PoseFacing, LooksBesideTheObjectOnTheSideOfTheArm)
{
  geometry_msgs::msg::PointStamped object;
  object.header.frame_id = "map";
  object.point.x = 1.2;
  object.point.y = -2.0;
  const auto beside = pointBeside(object, m_place);
  EXPECT_NEAR(beside.point.x, 1.35, 1e-9);
  EXPECT_NEAR(beside.point.y, -2.0, 1e-9);
  EXPECT_EQ(beside.header.frame_id, "map");
  object.point.x = 0.8;
  EXPECT_NEAR(pointBeside(object, m_place).point.x, 0.65, 1e-9);
}

TEST(PoseTowards, StopsBeforeThePoint)
{
  const auto robot = BT::convertFromString<geometry_msgs::msg::PoseStamped>("1.0;1.0;0.0");
  geometry_msgs::msg::Point person;
  person.x = 1.0;
  person.y = 4.0;
  const auto pose = poseTowards(person, robot, 1.2);
  EXPECT_NEAR(pose.pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(pose.pose.position.y, 2.8, 1e-9);
  EXPECT_NEAR(pose.pose.orientation.z, std::sqrt(0.5), 1e-9);
  EXPECT_EQ(pose.header.frame_id, "map");
}

TEST(PoseTowards, OnlyTurnsIfItIsAlreadyClose)
{
  const auto robot = BT::convertFromString<geometry_msgs::msg::PoseStamped>("1.0;1.0;0.0");
  geometry_msgs::msg::Point person;
  person.x = 1.0;
  person.y = 1.8;
  const auto pose = poseTowards(person, robot, 1.2);
  EXPECT_NEAR(pose.pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(pose.pose.orientation.z, std::sqrt(0.5), 1e-9);
}

TEST(ListenMode, ReadsTheThreeModes)
{
  using Goal = justina_interfaces::action::Listen::Goal;
  EXPECT_EQ(listenModeFromString("free_text"), Goal::FREE_TEXT);
  EXPECT_EQ(listenModeFromString("closed_set"), Goal::CLOSED_SET);
  EXPECT_EQ(listenModeFromString("yes_no"), Goal::YES_NO);
  EXPECT_FALSE(listenModeFromString("CLOSED_SET"));
}

TEST(ConvertPoint, ReadsXYZInTheMapFrame)
{
  const auto point = BT::convertFromString<geometry_msgs::msg::PointStamped>("2.0;-1.5;0.8");
  EXPECT_EQ(point.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(point.point.x, 2.0);
  EXPECT_DOUBLE_EQ(point.point.y, -1.5);
  EXPECT_DOUBLE_EQ(point.point.z, 0.8);
  EXPECT_THROW(
    BT::convertFromString<geometry_msgs::msg::PointStamped>("1.0;2.0"), BT::RuntimeError);
}

TEST(HasWord, OnlyCountsWholeWords)
{
  using justina_bt_nodes::hasAnyWord;
  EXPECT_TRUE(hasAnyWord("Please, stop!", "stop;here"));
  EXPECT_TRUE(hasAnyWord("We are HERE.", "stop;here"));
  EXPECT_FALSE(hasAnyWord("nonstop, there", "stop;here"));
  EXPECT_FALSE(hasAnyWord("", "stop;here"));
}

TEST(GazeMode, ReadsTheNames)
{
  using Goal = justina_interfaces::action::Gaze::Goal;
  EXPECT_EQ(gazeModeFromString("fixed"), Goal::FIXED);
  EXPECT_EQ(gazeModeFromString("look_along_path"), Goal::LOOK_ALONG_PATH);
  EXPECT_EQ(gazeModeFromString("guide"), Goal::GUIDE);
  EXPECT_FALSE(gazeModeFromString("LOOK_ALONG_PATH"));
}

TEST(ArmName, ReadsTheNames)
{
  using justina_interfaces::msg::Arm;
  EXPECT_EQ(justina_bt_nodes::armFromString("any"), Arm::ANY);
  EXPECT_EQ(justina_bt_nodes::armFromString("left"), Arm::LEFT);
  EXPECT_EQ(justina_bt_nodes::armFromString("both"), Arm::BOTH);
  EXPECT_FALSE(justina_bt_nodes::armFromString("Left"));
}

TEST(CenterOf, KeepsTheFrameOfTheDetection)
{
  justina_interfaces::msg::Detection detection;
  detection.detection.header.frame_id = "map";
  detection.detection.bbox.center.position.x = 2.0;
  detection.detection.bbox.center.position.z = 0.8;
  const auto center = justina_bt_nodes::centerOf(detection);
  EXPECT_EQ(center.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(center.point.x, 2.0);
  EXPECT_DOUBLE_EQ(center.point.z, 0.8);
}

TEST(PickGoal, TakesTheObjectOfTheDetection)
{
  justina_interfaces::msg::Detection detection;
  detection.detection.header.frame_id = "map";
  detection.detection.results.emplace_back().hypothesis.class_id = "coke";
  detection.detection.bbox.center.position.x = 2.0;
  detection.detection.bbox.size.z = 0.12;

  const auto goal = justina_bt_nodes::pickGoalOf(detection);
  EXPECT_EQ(goal.object_id, "coke");
  EXPECT_EQ(goal.object_pose.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(goal.object_pose.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(goal.object_size.z, 0.12);
}

TEST(PeopleMode, ReadsTheNames)
{
  using Goal = justina_interfaces::action::PerceivePeople::Goal;
  EXPECT_EQ(justina_bt_nodes::peopleModeFromString("find"), Goal::FIND);
  EXPECT_EQ(justina_bt_nodes::peopleModeFromString("register"), Goal::REGISTER);
  EXPECT_EQ(justina_bt_nodes::peopleModeFromString("match"), Goal::MATCH);
  EXPECT_EQ(justina_bt_nodes::peopleModeFromString("photo"), Goal::PHOTO);
  EXPECT_FALSE(justina_bt_nodes::peopleModeFromString("hands"));
}

TEST(PlacementModeFromString, ReadsTheModesOfTheSkill)
{
  using Goal = justina_interfaces::action::PerceivePlacement::Goal;
  EXPECT_EQ(justina_bt_nodes::placementModeFromString("free_space"), Goal::FREE_SPACE);
  EXPECT_EQ(
    justina_bt_nodes::placementModeFromString("next_to_category"), Goal::NEXT_TO_CATEGORY);
  EXPECT_EQ(justina_bt_nodes::placementModeFromString("free_seat"), Goal::FREE_SEAT);
  EXPECT_EQ(
    justina_bt_nodes::placementModeFromString("into_container"), Goal::INTO_CONTAINER);
  EXPECT_FALSE(justina_bt_nodes::placementModeFromString("stack"));
}

TEST(OwnershipFromString, ReadsTheStates)
{
  using justina_interfaces::msg::ObjectSighting;
  using justina_bt_nodes::ownershipFromString;
  EXPECT_EQ(ownershipFromString("at_location"), ObjectSighting::OWNERSHIP_AT_LOCATION);
  EXPECT_EQ(ownershipFromString("held_by_robot"), ObjectSighting::OWNERSHIP_HELD_BY_ROBOT);
  EXPECT_EQ(ownershipFromString("held_by_person"), ObjectSighting::OWNERSHIP_HELD_BY_PERSON);
  EXPECT_EQ(ownershipFromString("missing"), ObjectSighting::OWNERSHIP_UNKNOWN);
  EXPECT_FALSE(ownershipFromString("lost"));
}

TEST(IdOf, PrefersTheKnowledgeBase)
{
  justina_interfaces::msg::Person person;
  person.track_id = 7;
  EXPECT_EQ(justina_bt_nodes::idOf(person), "7");
  person.person_id = "alex";
  EXPECT_EQ(justina_bt_nodes::idOf(person), "alex");
}
