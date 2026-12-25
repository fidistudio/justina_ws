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
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;
using justina_bt_nodes::Keep;
using justina_bt_nodes::SkillConfigs;
using justina_bt_nodes::SkillRegistry;
using lifecycle_msgs::msg::State;

namespace
{

/// Fake Skills (lifecycle nodes that accept every transition) named after
/// their keep, and a registry over them with the budget each test chooses.
class SkillPolicyTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  SkillPolicyTest()
  : m_executive{std::make_shared<rclcpp::Node>("executive")}
  {
    m_executor.add_node(m_executive);
  }

  void makeRegistry(const SkillConfigs & skills, int vramBudgetMb)
  {
    for (const auto & [name, config] : skills) {
      auto skill = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name);
      m_executor.add_node(skill->get_node_base_interface());
      m_skills.emplace(name, std::move(skill));
    }
    m_registry.emplace(*m_executive, skills, vramBudgetMb, 5s);
    justina_bt_nodes::registerNodes(m_factory, m_executive, *m_registry);
  }

  /// Ticks the tree, spinning every node in between, until it finishes.
  BT::NodeStatus run(const std::string & body)
  {
    auto tree = m_factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Main">)" + body + "</BehaviorTree></root>");
    return spinUntilDone([&tree] {return tree.tickOnce();});
  }

  /// Calls applyProfile() like the idle executive, until every Skill is settled.
  void applyProfile()
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      m_registry->applyProfile();
      m_executor.spin_some(10ms);
    }
  }

  [[nodiscard]] std::uint8_t state(const std::string & skill) const
  {
    return m_skills.at(skill)->get_current_state().id();
  }

  rclcpp::Node::SharedPtr m_executive;
  std::map<std::string, rclcpp_lifecycle::LifecycleNode::SharedPtr> m_skills;
  rclcpp::executors::SingleThreadedExecutor m_executor;
  std::optional<SkillRegistry> m_registry;
  BT::BehaviorTreeFactory m_factory;

private:
  BT::NodeStatus spinUntilDone(const std::function<BT::NodeStatus()> & tick)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    auto status = tick();
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
      m_executor.spin_some(10ms);
      status = tick();
    }
    return status;
  }
};

const SkillConfigs kOneOfEach{
  {"hot", {.lifecycleNode = "/hot", .keep = Keep::Hot}},
  {"warm", {.lifecycleNode = "/warm", .keep = Keep::Warm}},
  {"cold", {.lifecycleNode = "/cold", .keep = Keep::Cold}},
};

}  // namespace

TEST(Keep, ParsesTheThreeKeeps)
{
  EXPECT_EQ(justina_bt_nodes::keepFromString("hot"), Keep::Hot);
  EXPECT_EQ(justina_bt_nodes::keepFromString("warm"), Keep::Warm);
  EXPECT_EQ(justina_bt_nodes::keepFromString("cold"), Keep::Cold);
  EXPECT_EQ(justina_bt_nodes::keepFromString("lukewarm"), std::nullopt);
}

TEST_F(SkillPolicyTest, ApplyProfileTakesEachSkillToItsKeep)
{
  makeRegistry(kOneOfEach, 0);
  applyProfile();
  EXPECT_EQ(state("hot"), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(state("warm"), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(state("cold"), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(SkillPolicyTest, ReleaseSkillGoesBackToTheKeep)
{
  makeRegistry(kOneOfEach, 0);
  const std::string prepareAll =
    R"(
    <Sequence>
      <PrepareSkill skill="hot" state="active"/>
      <PrepareSkill skill="warm" state="active"/>
      <PrepareSkill skill="cold" state="active"/>
    </Sequence>)";
  ASSERT_EQ(run(prepareAll), BT::NodeStatus::SUCCESS);

  const std::string releaseAll =
    R"(
    <Sequence>
      <ReleaseSkill skill="hot"/>
      <ReleaseSkill skill="warm"/>
      <ReleaseSkill skill="cold"/>
    </Sequence>)";
  EXPECT_EQ(run(releaseAll), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state("hot"), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(state("warm"), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(state("cold"), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(SkillPolicyTest, AHotSkillIsNeverLowered)
{
  makeRegistry(kOneOfEach, 0);
  EXPECT_EQ(run(R"(<PrepareSkill skill="hot" state="inactive"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state("hot"), State::PRIMARY_STATE_ACTIVE);
}

TEST_F(SkillPolicyTest, ReleaseSkillFailsForAnUnknownSkill)
{
  makeRegistry(kOneOfEach, 0);
  EXPECT_EQ(run(R"(<ReleaseSkill skill="nobody"/>)"), BT::NodeStatus::FAILURE);
}

TEST_F(SkillPolicyTest, UnloadsAWarmSkillWhenAnotherDoesNotFit)
{
  makeRegistry(
    {{"detector", {.lifecycleNode = "/detector", .keep = Keep::Warm, .vramMb = 800}},
      {"llm", {.lifecycleNode = "/llm", .keep = Keep::Cold, .vramMb = 500}}},
    1000);
  applyProfile();
  ASSERT_EQ(state("detector"), State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(run(R"(<PrepareSkill skill="llm" state="active"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state("llm"), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(state("detector"), State::PRIMARY_STATE_UNCONFIGURED);

  // Once llm is released (cold), the idle executive loads the warm one again.
  EXPECT_EQ(run(R"(<ReleaseSkill skill="llm"/>)"), BT::NodeStatus::SUCCESS);
  applyProfile();
  EXPECT_EQ(state("detector"), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(SkillPolicyTest, ApplyProfileLeavesColdTheWarmSkillsThatDoNotFit)
{
  makeRegistry(
    {{"a", {.lifecycleNode = "/a", .keep = Keep::Warm, .vramMb = 800}},
      {"b", {.lifecycleNode = "/b", .keep = Keep::Warm, .vramMb = 800}}},
    1000);
  applyProfile();
  EXPECT_EQ(state("a"), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(state("b"), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(SkillPolicyTest, CountsTheSkillsAlreadyLoadedWhenTheExecutiveStarts)
{
  makeRegistry(
    {{"a", {.lifecycleNode = "/a", .keep = Keep::Warm, .vramMb = 800}},
      {"b", {.lifecycleNode = "/b", .keep = Keep::Warm, .vramMb = 500}}},
    1000);
  m_skills.at("b")->configure();  // loaded by an earlier run of the executive
  applyProfile();
  EXPECT_EQ(state("a"), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(state("b"), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(SkillPolicyTest, CountsOnceTheModelThatTwoSkillsShare)
{
  makeRegistry(
    {{"detect", {.lifecycleNode = "/detect", .keep = Keep::Warm, .vramMb = 800, .model = "yolo"}},
      {"place", {.lifecycleNode = "/place", .keep = Keep::Cold, .vramMb = 800, .model = "yolo"}},
      {"llm", {.lifecycleNode = "/llm", .keep = Keep::Cold, .vramMb = 500}}},
    1000);
  applyProfile();
  EXPECT_EQ(run(R"(<PrepareSkill skill="place" state="active"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state("detect"), State::PRIMARY_STATE_INACTIVE);

  // The model is freed only when both Skills let it go.
  EXPECT_EQ(run(R"(<PrepareSkill skill="place" state="inactive"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(run(R"(<PrepareSkill skill="llm" state="active"/>)"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state("detect"), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(state("place"), State::PRIMARY_STATE_UNCONFIGURED);
}
