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
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_interfaces/action/say.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;
using justina_interfaces::action::Say;

namespace
{

/// A Say Skill that takes every sentence, unless the test says not to, and finishes one only
/// when the test says so.
class AnnounceTest : public ::testing::Test
{
protected:
  using GoalHandle = rclcpp_action::ServerGoalHandle<Say>;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  AnnounceTest()
  {
    m_executor.add_node(m_skill->get_node_base_interface());
    m_executor.add_node(m_executive);
    justina_bt_nodes::registerNodes(m_factory, m_executive, m_registry);
  }

  /// Spins both nodes, as the executive does between ticks, until isDone or 5 s.
  bool spinUntil(const std::function<bool()> & isDone)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!isDone()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      m_executor.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    return true;
  }

  BT::Tree treeOf(const std::string & body)
  {
    return m_factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><Sequence>)" + body +
      "</Sequence></BehaviorTree></root>");
  }

  BT::NodeStatus run(BT::Tree & tree)
  {
    auto status = BT::NodeStatus::RUNNING;
    spinUntil([&] {
        status = tree.tickOnce();
        return status != BT::NodeStatus::RUNNING;
      });
    return status;
  }

  bool m_isAccepting{true};
  std::vector<std::shared_ptr<GoalHandle>> m_goals;

private:
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> m_skill{
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("say", "hri")};
  rclcpp::Node::SharedPtr m_executive{std::make_shared<rclcpp::Node>("executive")};
  rclcpp_action::Server<Say>::SharedPtr m_server{rclcpp_action::create_server<Say>(
      m_skill, "say",
      [this](const auto &, const auto &) {
        return m_isAccepting ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> & goal) {m_goals.push_back(goal);})};
  justina_bt_nodes::SkillRegistry m_registry{
    *m_executive, {{"say", {.lifecycleNode = "/hri/say"}}}, 0, 5s};
  rclcpp::executors::SingleThreadedExecutor m_executor;
  BT::BehaviorTreeFactory m_factory;
};

}  // namespace

TEST_F(AnnounceTest, GoesOnWhileSheTalksAndTheTreeMayEnd)
{
  {
    auto tree = treeOf(R"(<Announce template_key="object.picked" slots="object=red_cup"/>)");
    EXPECT_EQ(run(tree), BT::NodeStatus::SUCCESS);
  }
  ASSERT_EQ(m_goals.size(), 1U);
  EXPECT_TRUE(m_goals[0]->is_active());  // nobody canceled it
  EXPECT_EQ(m_goals[0]->get_goal()->template_key, "object.picked");
  EXPECT_EQ(m_goals[0]->get_goal()->slots.at(0).value, "red cup");

  m_goals[0]->succeed(std::make_shared<Say::Result>());  // the node is gone
  EXPECT_TRUE(spinUntil([n = 0]() mutable {return ++n > 20;}));
}

TEST_F(AnnounceTest, AQuestionComesAfterIt)
{
  auto tree = treeOf(
    R"(<Announce template_key="object.picked"/><Say template_key="ask.order"/>)");
  EXPECT_TRUE(spinUntil([&] {
      EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);  // Say does wait
      return m_goals.size() == 2;
    }));
  ASSERT_EQ(m_goals.size(), 2U);
  EXPECT_EQ(m_goals[0]->get_goal()->template_key, "object.picked");
  EXPECT_EQ(m_goals[1]->get_goal()->template_key, "ask.order");

  for (const auto & goal : m_goals) {
    goal->succeed(std::make_shared<Say::Result>());
  }
  EXPECT_EQ(run(tree), BT::NodeStatus::SUCCESS);
}

TEST_F(AnnounceTest, ASentenceThatIsNotSaidDoesNotFailTheTask)
{
  m_isAccepting = false;
  auto rejected = treeOf(R"(<Announce template_key="object.picked"/>)");
  EXPECT_EQ(run(rejected), BT::NodeStatus::SUCCESS);
  auto malformed = treeOf(R"(<Announce template_key="object.picked" slots="coke"/>)");
  EXPECT_EQ(run(malformed), BT::NodeStatus::SUCCESS);
}
