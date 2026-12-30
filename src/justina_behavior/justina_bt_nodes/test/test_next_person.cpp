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

#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_bt_nodes/next_person.hpp"
#include "justina_interfaces/msg/person.hpp"

using justina_bt_nodes::Fit;
using justina_bt_nodes::fitOf;
using justina_interfaces::msg::Person;

TEST(FitOf, ReadsGesturesAndPostures)
{
  Person person;
  person.gesture = Person::GESTURE_RAISING_LEFT_ARM;
  person.posture = Person::POSTURE_SITTING;
  EXPECT_EQ(fitOf(person, "raising_the_left_arm"), Fit::Yes);
  EXPECT_EQ(fitOf(person, "raising_the_right_arm"), Fit::No);
  EXPECT_EQ(fitOf(person, "waving"), Fit::No);
  EXPECT_EQ(fitOf(person, "sitting"), Fit::Yes);
  EXPECT_EQ(fitOf(person, "standing"), Fit::No);
  EXPECT_EQ(fitOf(person, ""), Fit::Yes);
}

TEST(FitOf, ReadsTheColorOfTheShirt)
{
  Person person;
  EXPECT_EQ(fitOf(person, "wearing_red"), Fit::No);
  auto & color = person.attributes.emplace_back();
  color.key = "shirt_color";
  color.value = "red";
  EXPECT_EQ(fitOf(person, "wearing_red"), Fit::Yes);
  EXPECT_EQ(fitOf(person, "wearing_blue"), Fit::No);
}

TEST(FitOf, OnlyThePersonKnowsTheNameUntilRecognized)
{
  Person person;
  EXPECT_EQ(fitOf(person, "alex"), Fit::Maybe);
  person.person_id = "alex";
  EXPECT_EQ(fitOf(person, "alex"), Fit::Yes);
  EXPECT_EQ(fitOf(person, "jane"), Fit::No);
}

class NextPerson : public testing::Test
{
protected:
  NextPerson()
  {
    m_factory.registerNodeType<justina_bt_nodes::NextPerson>("NextPerson");
  }

  /// Everybody she sees now, standing at those x.
  void see(const std::vector<double> & xs)
  {
    std::vector<Person> people;
    for (const auto x : xs) {
      auto & person = people.emplace_back();
      person.track_id = ++m_tracks;
      person.pose.header.frame_id = "map";
      person.pose.pose.position.x = x;
    }
    m_blackboard->set("people", people);
  }

  BT::NodeStatus take(const std::string & ports = "")
  {
    return m_factory.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><NextPerson people=\"{people}\" "
      "seen=\"{seen}\" count=\"{count}\" person_id=\"{person}\" " + ports +
      "/></BehaviorTree></root>", m_blackboard).tickWhileRunning();
  }

  BT::BehaviorTreeFactory m_factory;
  BT::Blackboard::Ptr m_blackboard{BT::Blackboard::create()};
  std::uint32_t m_tracks{0};
};

TEST_F(NextPerson, TakesEachPersonOnce)
{
  see({1.0, 3.0});
  EXPECT_EQ(take(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_blackboard->get<std::string>("person"), "1");
  EXPECT_EQ(take(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_blackboard->get<std::string>("person"), "2");
  EXPECT_EQ(take(), BT::NodeStatus::FAILURE);

  see({3.1, 5.0});  // the second one again, with another track, and somebody new
  EXPECT_EQ(take(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(take(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_blackboard->get<int>("count"), 3);
}

TEST_F(NextPerson, SaysWhatThePersonDoes)
{
  Person person;
  person.posture = Person::POSTURE_LYING;
  m_blackboard->set("people", std::vector{person});
  EXPECT_EQ(take("posture=\"{posture}\" gesture=\"{gesture}\""), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_blackboard->get<std::string>("posture"), "lying_down");
  EXPECT_EQ(m_blackboard->get<std::string>("gesture"), "");
}

TEST_F(NextPerson, LeavesOutWhoeverIsFar)
{
  m_blackboard->set("robot", geometry_msgs::msg::PoseStamped{});
  see({4.0});
  EXPECT_EQ(take("near=\"{robot}\""), BT::NodeStatus::FAILURE);
  EXPECT_EQ(take("near=\"{robot}\" max_distance=\"5.0\""), BT::NodeStatus::SUCCESS);
}
