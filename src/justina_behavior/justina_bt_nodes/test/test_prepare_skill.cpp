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
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;
using justina_bt_nodes::SkillRegistry;
using lifecycle_msgs::msg::State;

namespace
{

/// A Skill that does nothing; its lifecycle services are the real ones.
class PrepareSkillTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  PrepareSkillTest()
  : m_skill{std::make_shared<rclcpp_lifecycle::LifecycleNode>("fake_skill")},
    m_executive{std::make_shared<rclcpp::Node>("executive")},
    m_registry{*m_executive, {{"fake", {.lifecycleNode = "/fake_skill"}}}, 0, 5s}
  {
    m_executor.add_node(m_skill->get_node_base_interface());
    m_executor.add_node(m_executive);
    justina_bt_nodes::registerNodes(m_factory, m_executive, m_registry);
  }

  /// Ticks the tree, spinning both nodes in between, until it finishes.
  BT::NodeStatus run(const std::string & body)
  {
    auto tree = m_factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Main">)" + body + "</BehaviorTree></root>");
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    auto status = tree.tickOnce();
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
      m_executor.spin_some(10ms);
      status = tree.tickOnce();
    }
    return status;
  }

  [[nodiscard]] std::uint8_t skillState() const
  {
    return m_skill->get_current_state().id();
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr m_skill;
  rclcpp::Node::SharedPtr m_executive;
  rclcpp::executors::SingleThreadedExecutor m_executor;
  SkillRegistry m_registry;
  BT::BehaviorTreeFactory m_factory;
};

}  // namespace

TEST_F(PrepareSkillTest, ConfiguresAndActivatesAnUnconfiguredSkill)
{
  ASSERT_EQ(skillState(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(run(R"(<PrepareSkill skill="fake" state="active"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(skillState(), State::PRIMARY_STATE_ACTIVE);
}

TEST_F(PrepareSkillTest, StopsAtInactiveAndGoesBack)
{
  EXPECT_EQ(run(R"(<PrepareSkill skill="fake" state="inactive"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(skillState(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(run(R"(<PrepareSkill skill="fake" state="active"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(run(R"(<PrepareSkill skill="fake" state="inactive"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(skillState(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PrepareSkillTest, FailsForAnUnknownSkillOrState)
{
  EXPECT_EQ(run(R"(<PrepareSkill skill="nobody" state="active"/>)"), BT::NodeStatus::FAILURE);
  EXPECT_EQ(run(R"(<PrepareSkill skill="fake" state="finalized"/>)"), BT::NodeStatus::FAILURE);
}

TEST_F(PrepareSkillTest, SayRefusesASkillOutsideTheRegistry)
{
  EXPECT_THROW(run(R"(<Say text="Hello."/>)"), BT::RuntimeError);
}
