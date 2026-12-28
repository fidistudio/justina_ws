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

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <tuple>
#include <variant>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/plan_nodes.hpp"
#include "justina_executive/task_catalog.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

class Missions : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  Missions()
  {
    justina_bt_nodes::registerNodes(m_factory, m_node, m_registry);
    justina_executive::registerPlanNodes(m_factory, m_compiler);
  }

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
  justina_executive::TaskCatalog m_catalog{
    justina_executive::TaskCatalog::fromYaml(TASKS_FILE)};
  justina_executive::PlanCompiler m_compiler{
    m_catalog, std::filesystem::path{MISSIONS_DIR} / "../tasks.xml"};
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

/// Every example of the catalog must be a plan with a tree that builds: the
/// arguments of the Task are the ports of its tree.
TEST_F(Missions, EveryTaskBuilds)
{
  for (const auto & task : nlohmann::json::parse(m_catalog.toJsonSchema())) {
    for (const auto & example : task["examples"]) {
      SCOPED_TRACE(example["say"].get<std::string>());
      justina_executive::Plan plan(1);
      plan[0].task = task["name"];
      for (const auto & [key, value] : example["args"].items()) {
        auto & arg = plan[0].args.emplace_back();
        arg.key = key;
        arg.value = value;
        std::ranges::replace(arg.value, ' ', '_');
      }
      const auto compiled = m_compiler.compile(plan);
      const auto * trees = std::get_if<justina_executive::CompiledPlan>(&compiled);
      ASSERT_NE(trees, nullptr);
      EXPECT_NO_THROW(std::ignore = m_factory.createTreeFromText(trees->checks));
      EXPECT_NO_THROW(std::ignore = m_factory.createTreeFromText(trees->plan));
    }
  }
}

TEST_F(Missions, RunPlanEndsLikeItsTree)
{
  const auto run = [this](const std::string & node) {
      auto blackboard = BT::Blackboard::create();
      blackboard->set(
        "tree", "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Plan\"><Sequence>"
        "<Sleep msec=\"20\"/><" + node + "/></Sequence></BehaviorTree></root>");
      return m_factory.createTreeFromText(
        "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\">"
        "<RunPlan tree=\"{tree}\"/></BehaviorTree></root>", blackboard).tickWhileRunning();
    };
  EXPECT_EQ(run("AlwaysSuccess"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(run("AlwaysFailure"), BT::NodeStatus::FAILURE);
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

/// FindObject with two places to look, the desk and then the white table, and without
/// Skills. It counts what she does.
class FindObject : public Missions
{
protected:
  /// She sees the object in the look number seenAt; 0 is never.
  BT::NodeStatus run(int seenAt)
  {
    m_factory.registerBehaviorTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "../tasks/find_object.xml");
    for (const auto * node : {"PrepareSkill", "ReleaseSkill", "Gaze", "MoveToNamedPose", "Say"}) {
      m_factory.addSubstitutionRule("*" + std::string{node} + "*", BT::TestNodeConfig{});
    }
    BT::TestNodeConfig resolve;
    resolve.success_script = "display_name := 'a place'";
    m_factory.addSubstitutionRule("*ResolveLocation*", resolve);
    BT::TestNodeConfig search;
    search.success_script = "places := 'desk;white_table'";
    m_factory.addSubstitutionRule("*GetSearchPlan*", search);
    m_factory.addSubstitutionRule("*NavigateTo*", counting(m_trips));
    m_factory.addSubstitutionRule("*UpdateObject*", counting(m_updates));
    BT::TestNodeConfig detect;
    detect.complete_func = [this, seenAt] {
        return ++m_looks == seenAt ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      };
    detect.failure_script = "code := 1";
    m_factory.addSubstitutionRule("*DetectObjects*", detect);
    auto blackboard = BT::Blackboard::create();
    blackboard->set("object", std::string{"coke"});
    blackboard->set("location", m_location);
    return m_factory.createTree("FindObject", blackboard).tickWhileRunning();
  }

  std::string m_location;
  int m_trips{0};
  int m_looks{0};
  int m_updates{0};

private:
  static BT::TestNodeConfig counting(int & count)
  {
    BT::TestNodeConfig config;
    config.complete_func = [&count] {
        ++count;
        return BT::NodeStatus::SUCCESS;
      };
    return config;
  }
};

TEST_F(FindObject, StopsWhereSheSeesIt)
{
  EXPECT_EQ(run(1), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_trips, 1);
  EXPECT_EQ(m_updates, 1);
}

TEST_F(FindObject, GoesToTheNextPlaceIfItIsNotThere)
{
  EXPECT_EQ(run(3), BT::NodeStatus::SUCCESS);  // she looks twice at each place
  EXPECT_EQ(m_trips, 2);
  EXPECT_EQ(m_updates, 2);  // missing from the first one, seen at the second one
}

TEST_F(FindObject, NotFindingItIsAnAnswer)
{
  EXPECT_EQ(run(0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_trips, 2);
  EXPECT_EQ(m_looks, 4);
}

TEST_F(FindObject, OnlyLooksWhereThePersonSaid)
{
  m_location = "shelf";
  EXPECT_EQ(run(0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_trips, 1);
}
