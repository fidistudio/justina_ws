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
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/plan_nodes.hpp"
#include "justina_executive/task_catalog.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_interfaces/msg/detection.hpp"
#include "justina_interfaces/msg/person.hpp"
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
        if (task["parameters"]["properties"][key]["kind"] != "text") {
          std::ranges::replace(arg.value, ' ', '_');  // as an id
        }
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

TEST_F(Missions, APlanSeesTheGlobalsOfTheMission)
{
  auto blackboard = BT::Blackboard::create();
  blackboard->set("place", std::string{"entrance"});
  blackboard->set(
    "tree", std::string{"<root BTCPP_format=\"4\"><BehaviorTree ID=\"Plan\">"
      "<ScriptCondition code=\"@place == 'entrance'\"/></BehaviorTree></root>"});
  EXPECT_EQ(
    m_factory.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\">"
      "<RunPlan tree=\"{tree}\"/></BehaviorTree></root>", blackboard).tickWhileRunning(),
    BT::NodeStatus::SUCCESS);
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

/// CarryTo on a short way: the base is already near, and the arm takes a while.
class CarryTo : public Missions
{
protected:
  BT::NodeStatus run(BT::NodeStatus armEnds)
  {
    m_factory.registerBehaviorTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "../subtrees/put_down.xml");
    m_factory.addSubstitutionRule("*Gaze*", BT::TestNodeConfig{});
    // The first drive never ends by itself: it has to be stopped.
    m_factory.unregisterBuilder("NavigateTo");
    m_factory.registerBuilder<Drive>("NavigateTo", [this](const auto & name, const auto & config) {
        return std::make_unique<Drive>(name, config, m_drives, m_isArmReady);
      });
    BT::TestNodeConfig arm;
    arm.async_delay = std::chrono::milliseconds{300};
    arm.complete_func = [this, armEnds] {
        m_isArmReady = armEnds == BT::NodeStatus::SUCCESS;
        return armEnds;
      };
    m_factory.addSubstitutionRule("*MoveToNamedPose*", arm);
    return m_factory.createTree("CarryTo").tickWhileRunning();
  }

  int m_drives{0};

private:
  class Drive : public BT::StatefulActionNode
  {
public:
    Drive(
      const std::string & name, const BT::NodeConfig & config, int & drives,
      const bool & isArmReady)
    : BT::StatefulActionNode{name, config}, m_drives{drives}, m_isArmReady{isArmReady} {}

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<std::string>("goal"), BT::OutputPort<double>("distance")};
    }

    BT::NodeStatus onStart() override
    {
      ++m_drives;
      setOutput("distance", 0.4);
      return m_isArmReady ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
    void onHalted() override {}

private:
    int & m_drives;
    const bool & m_isArmReady;
  };

  bool m_isArmReady{false};
};

TEST_F(CarryTo, WaitsForTheArmBeforeTheTable)
{
  EXPECT_EQ(run(BT::NodeStatus::SUCCESS), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_drives, 2);
}

TEST_F(CarryTo, NeverGoesToTheTableWithTheArmOut)
{
  EXPECT_EQ(run(BT::NodeStatus::FAILURE), BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_drives, 1);
}

TEST_F(Missions, PutDownStepsBackIfTheRobotTouchesSomething)
{
  m_factory.registerBehaviorTreeFromFile(
    std::filesystem::path{MISSIONS_DIR} / "../subtrees/put_down.xml");
  m_factory.addSubstitutionRule("*PerceivePlacement*", BT::TestNodeConfig{});
  m_factory.addSubstitutionRule("*NavigateTo*", BT::TestNodeConfig{});
  BT::TestNodeConfig face;
  face.success_script = "is_seen := true";
  m_factory.addSubstitutionRule("*FaceObject*", face);
  // Slower than Place, because the first one to end stops the other.
  BT::TestNodeConfig gaze;
  gaze.async_delay = std::chrono::milliseconds{50};
  m_factory.addSubstitutionRule("*Gaze*", gaze);
  std::vector<std::string> steps;
  const auto step = [&steps](const std::string & name, BT::NodeStatus status) {
      BT::TestNodeConfig config;
      config.complete_func = [&steps, name, status] {
          steps.push_back(name);
          return status;
        };
      return config;
    };
  m_factory.addSubstitutionRule("*BackUp*", step("back", BT::NodeStatus::SUCCESS));
  m_factory.addSubstitutionRule("*MoveToNamedPose*", step("carry", BT::NodeStatus::SUCCESS));
  auto place = step("place", BT::NodeStatus::FAILURE);
  place.failure_script = "code := 5";
  m_factory.addSubstitutionRule("*/Place::*", place);

  EXPECT_EQ(m_factory.createTree("PutDown").tickWhileRunning(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(
    steps, (std::vector<std::string>{
    "place", "back", "carry", "place", "back", "carry", "place"}));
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

/// The Tasks with people and those that count, without Skills. PerceivePeople and
/// DetectObjects answer what the test says and the rest works; the test reads what she says.
class PeopleTasks : public Missions
{
protected:
  using Detection = justina_interfaces::msg::Detection;
  using Person = justina_interfaces::msg::Person;

  PeopleTasks()
  {
    m_blackboard->set("operator", geometry_msgs::msg::PoseStamped{});
    for (const auto * node :
      {"PrepareSkill", "ReleaseSkill", "Gaze", "MoveToNamedPose", "NavigateTo", "Sleep"})
    {
      m_factory.addSubstitutionRule("*" + std::string{node} + "*", BT::TestNodeConfig{});
    }
    BT::TestNodeConfig resolve;
    resolve.success_script = "display_name := 'hallway'";
    m_factory.addSubstitutionRule("*ResolveLocation*", resolve);

    replace(
      "GetRobotPose", {BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose")},
      [](BT::TreeNode & self) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        self.setOutput("pose", pose);
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "PerceivePeople",
      {BT::InputPort<std::string>("mode"), BT::InputPort<float>("timeout_s"),
        BT::InputPort<bool>("want_attributes"), BT::OutputPort<std::string>("person_id"),
        BT::OutputPort<std::vector<Person>>("people"), BT::OutputPort<std::uint8_t>("code")},
      [this](BT::TreeNode & self) {
        const auto people = m_see(m_looks++);
        self.setOutput("people", people);
        if (m_hasCamera) {
          self.setOutput("code", static_cast<std::uint8_t>(people.empty() ? 1 : 0));
        }
        return people.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      });
    replace(
      "DetectObjects",
      {BT::InputPort<std::string>("queries"),
        BT::OutputPort<std::vector<Detection>>("detections"),
        BT::OutputPort<std::uint8_t>("code")},
      [this](BT::TreeNode & self) {
        std::vector<Detection> detections;
        for (const auto x : m_table(m_looks++)) {
          detections.emplace_back().detection.bbox.center.position.x = x;
        }
        self.setOutput("detections", detections);
        if (m_hasCamera) {
          self.setOutput("code", static_cast<std::uint8_t>(detections.empty() ? 1 : 0));
        }
        return detections.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      });
    replace(
      "Say",
      {BT::InputPort<std::string>("template_key"), BT::InputPort<std::string>("slots"),
        BT::InputPort<std::string>("text")},
      [this](BT::TreeNode & self) {
        const auto key = self.getInput<std::string>("template_key").value_or("");
        m_said.push_back(key + '|' + self.getInput<std::string>("slots").value_or(""));
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::OutputPort<std::string>("entity_id"),
        BT::InputPort<int>("min_silence_ms"), BT::InputPort<float>("max_utterance_s"),
        BT::OutputPort<std::string>("text")},
      [this](BT::TreeNode & self) {
        self.setOutput("entity_id", std::string{++m_questions == m_yesTo ? "yes" : "no"});
        return BT::NodeStatus::SUCCESS;
      });
  }

  static Person personAt(double x, std::uint8_t gesture = Person::GESTURE_NONE)
  {
    Person person;
    person.pose.header.frame_id = "map";
    person.pose.pose.position.x = x;
    person.gesture = gesture;
    return person;
  }

  BT::NodeStatus run(const std::string & task)
  {
    return m_factory.createTreeFromText(
      "<root BTCPP_format=\"4\" main_tree_to_execute=\"Plan\"><include path=\"" +
      (std::filesystem::path{MISSIONS_DIR} / "../tasks.xml").string() +
      "\"/><BehaviorTree ID=\"Plan\"><SubTree " + task + "/></BehaviorTree></root>",
      m_blackboard).tickWhileRunning();
  }

  std::function<std::vector<Person>(int)> m_see;  // what she sees in each look, from 0
  std::function<std::vector<double>(int)> m_table;  // where the objects of each look are
  bool m_hasCamera{true};
  int m_yesTo{0};  // which question gets a yes; 0 is none
  int m_questions{0};
  std::vector<std::string> m_said;

private:
  void replace(
    const std::string & name, const BT::PortsList & ports,
    const BT::SimpleActionNode::TickFunctor & tick)
  {
    m_factory.unregisterBuilder(name);
    m_factory.registerSimpleAction(name, tick, ports);
  }

  BT::Blackboard::Ptr m_blackboard{BT::Blackboard::create()};
  int m_looks{0};
};

TEST_F(PeopleTasks, CountsEachPersonOnce)
{
  m_see = [](int look) {
      return look < 6 ? std::vector{personAt(2.0), personAt(3.0)} :
             std::vector{personAt(3.1), personAt(5.0)};
    };
  EXPECT_EQ(
    run("ID=\"CountPeople\" description=\"\" location=\"hallway\""), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "count.result|what=people ;location=hallway;count=3");
}

TEST_F(PeopleTasks, CountsOnlyWhoFits)
{
  m_see = [](int) {return std::vector{personAt(2.0), personAt(3.0, Person::GESTURE_WAVING)};};
  EXPECT_EQ(
    run("ID=\"CountPeople\" description=\"waving\" location=\"hallway\""),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "count.result|what=people waving;location=hallway;count=1");
}

TEST_F(PeopleTasks, NobodyIsAnAnswerButNoCameraIsNot)
{
  const std::string count{"ID=\"CountPeople\" description=\"\" location=\"hallway\""};
  m_see = [](int) {return std::vector<Person>{};};
  EXPECT_EQ(run(count), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "count.result|what=people ;location=hallway;count=0");
  m_hasCamera = false;
  EXPECT_EQ(run(count), BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_said.back(), "look.failed|");
}

TEST_F(PeopleTasks, CountsTheObjectsOfTheWholeTable)
{
  const std::string count{"ID=\"CountObjects\" object=\"drinks\" location=\"table\""};
  m_table = [](int look) {  // two looks at each of the three views
      return look < 2 ? std::vector{-0.4} :
             look < 4 ? std::vector{-0.38, 0.1} : std::vector{0.1, 0.5};
    };
  EXPECT_EQ(run(count), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "count.result|what=drinks;location=hallway;count=3");

  m_table = [](int) {return std::vector<double>{};};
  EXPECT_EQ(run(count), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "count.result|what=drinks;location=hallway;count=0");
  m_hasCamera = false;
  EXPECT_EQ(run(count), BT::NodeStatus::FAILURE);
}

TEST_F(PeopleTasks, AsksEachPersonForTheName)
{
  m_see = [](int) {return std::vector{personAt(2.0), personAt(3.0)};};
  m_yesTo = 2;
  EXPECT_EQ(
    run("ID=\"FindPerson\" person=\"Alex\" location=\"hallway\""), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_questions, 2);
  EXPECT_EQ(m_said.back(), "person.found|");
}

TEST_F(PeopleTasks, ArrivesOnlyWithThePerson)
{
  const std::string guide{
    "ID=\"GuidePerson\" person=\"\" source=\"\" destination=\"hallway\""};
  m_see = [](int) {return std::vector{personAt(2.0)};};
  EXPECT_EQ(run(guide), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "guide.arrived|location=hallway");
}
