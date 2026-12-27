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

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <tuple>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "rclcpp/rclcpp.hpp"

class Missions : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  Missions() {justina_bt_nodes::registerNodes(m_factory, m_node, m_registry);}

  rclcpp::Node::SharedPtr m_node{std::make_shared<rclcpp::Node>("executive")};
  justina_bt_nodes::SkillRegistry m_registry{
    *m_node,
    {{"say", {.lifecycleNode = "/hri/say"}}, {"listen", {.lifecycleNode = "/hri/listen"}},
      {"interpret", {.lifecycleNode = "/reasoning/llm_server"}},
      {"gaze", {.lifecycleNode = "/gaze"}},
      {"manipulation", {.lifecycleNode = "/manipulation"}},
      {"detect_objects", {.lifecycleNode = "/perception/detect_objects"}},
      {"perceive_people", {.lifecycleNode = "/perception/perceive_people"}},
      {"perceive_placement", {.lifecycleNode = "/perception/perceive_placement"}}},
    0, std::chrono::seconds{1}};
  BT::BehaviorTreeFactory m_factory;
};

/// Every mission tree must build with the nodes of justina_bt_nodes: a typo
/// in a node or port name fails here and not in front of the referee.
TEST_F(Missions, EveryTreeBuilds)
{
  int count = 0;
  for (const auto & entry : std::filesystem::directory_iterator{MISSIONS_DIR}) {
    SCOPED_TRACE(entry.path().string());
    EXPECT_NO_THROW(std::ignore = m_factory.createTreeFromFile(entry.path()));
    ++count;
  }
  EXPECT_GT(count, 0);
}

/// ConfirmPlan with the answers given: "yes", "no" or "" (neither of them).
class ConfirmPlan : public Missions
{
protected:
  BT::NodeStatus run(const std::string & first, const std::string & second = "")
  {
    m_factory.registerBehaviorTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "../subtrees/confirm_plan.xml");
    m_factory.addSubstitutionRule("*Say*", answering("yes"));
    m_factory.addSubstitutionRule("*FirstAnswer", answering(first));
    m_factory.addSubstitutionRule("*SecondAnswer", answering(second));
    auto blackboard = BT::Blackboard::create();
    blackboard->set("summary", std::string{"go to the fridge"});
    blackboard->set("answer", std::string{});
    return m_factory.createTree("ConfirmPlan", blackboard).tickWhileRunning();
  }

private:
  static BT::TestNodeConfig answering(const std::string & answer)
  {
    BT::TestNodeConfig config;
    config.return_status = answer.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    config.success_script = "answer := '" + answer + "'";
    return config;
  }
};

TEST_F(ConfirmPlan, OnlyAYesConfirms)
{
  EXPECT_EQ(run("yes"), BT::NodeStatus::SUCCESS);
}

TEST_F(ConfirmPlan, ANoRejects)
{
  EXPECT_EQ(run("no"), BT::NodeStatus::FAILURE);
}

TEST_F(ConfirmPlan, AnUnclearAnswerIsAskedAgain)
{
  EXPECT_EQ(run("", "yes"), BT::NodeStatus::SUCCESS);
}

TEST_F(ConfirmPlan, SilenceNeverConfirms)
{
  EXPECT_EQ(run("", ""), BT::NodeStatus::FAILURE);
}

TEST_F(Missions, WaitToArriveWaitsUntilTheRobotIsNear)
{
  m_factory.registerBehaviorTreeFromFile(
    std::filesystem::path{MISSIONS_DIR} / "../subtrees/navigate.xml");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("distance", 1000.0);
  auto tree = m_factory.createTree("WaitToArrive", blackboard);

  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    tree.sleep(std::chrono::milliseconds{100});
  }
  blackboard->set("distance", 1.9);
  EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::SUCCESS);
}
