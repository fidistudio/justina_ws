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
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/plan_nodes.hpp"
#include "justina_executive/task_catalog.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_interfaces/msg/detection.hpp"
#include "justina_interfaces/msg/param_patch.hpp"
#include "justina_interfaces/msg/person.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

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
      {"detect_sound", {.lifecycleNode = "/hri/detect_sound"}},
      {"detect_call", {.lifecycleNode = "/hri/detect_call"}},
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

/// Groot2 opens the trees with justina.btproj, which has the ports of every node. If a node
/// changed, copy the file that this test leaves next to the one of trees/.
TEST_F(Missions, TheGroot2ProjectHasEveryNode)
{
  auto expected = BT::writeTreeNodesModelXML(m_factory);
  // The gpsr missions and the Tasks reach every subtree. The other missions are left out:
  // some of their trees have the name of a Task.
  expected.replace(
    0, expected.find('>') + 1,
    "<root BTCPP_format=\"4\" project_name=\"Justina\">\n"
    "    <include path=\"missions/gpsr.xml\"/>\n"
    "    <include path=\"missions/gpsr_together.xml\"/>\n"
    "    <include path=\"tasks.xml\"/>");

  const auto project = std::filesystem::path{MISSIONS_DIR} / "../justina.btproj";
  std::ostringstream current;
  current << std::ifstream{project}.rdbuf();
  if (current.str() != expected) {
    const auto updated = std::filesystem::absolute("justina.btproj");
    std::ofstream{updated} << expected;
    FAIL() << "a node changed; run: cp " << updated << ' ' << project.lexically_normal();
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
  place.failure_script = "code := side == 'right' ? 5 : 1";  // with the arm that it was told
  m_factory.addSubstitutionRule("*/Place::*", place);

  auto blackboard = BT::Blackboard::create();
  blackboard->set("arm_used", std::string{"right_arm"});
  EXPECT_EQ(
    m_factory.createTree("PutDown", blackboard).tickWhileRunning(), BT::NodeStatus::FAILURE);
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
    m_factory.addSubstitutionRule("LookAtPlace*ResolveLocation*", resolve);
    if (m_location == "office") {  // a room is not a place
      resolve.return_status = BT::NodeStatus::FAILURE;
    }
    m_factory.addSubstitutionRule("SearchPlaces*ResolveLocation*", resolve);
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

TEST_F(FindObject, GoesToTheTablesOfTheRoomThatThePersonSaid)
{
  m_location = "office";
  EXPECT_EQ(run(3), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_trips, 2);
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
    justina_executive::setPlanEntries(*m_blackboard);
    for (const auto * node :
      {"PrepareSkill", "ReleaseSkill", "MoveToNamedPose", "NavigateTo", "Sleep"})
    {
      m_factory.addSubstitutionRule("*" + std::string{node} + "*", BT::TestNodeConfig{});
    }
    BT::TestNodeConfig resolve;
    resolve.success_script = "display_name := 'hallway'";
    m_factory.addSubstitutionRule("*ResolveLocation*", resolve);

    replace(
      "Gaze",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("person_id"),
        BT::InputPort<geometry_msgs::msg::PointStamped>("point"), BT::InputPort<float>("pan"),
        BT::InputPort<float>("tilt"), BT::InputPort<std::uint8_t>("priority")},
      [this](BT::TreeNode & self) {
        m_gaze = self.getInput<std::string>("mode").value_or("");
        m_gazePerson = self.getInput<std::string>("person_id").value_or("");
        return BT::NodeStatus::SUCCESS;
      });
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
          auto & detection = detections.emplace_back().detection;
          detection.bbox.center.position.x = x;
          detection.results.emplace_back().hypothesis.class_id = "coke";
        }
        self.setOutput("detections", detections);
        if (m_hasCamera) {
          self.setOutput("code", static_cast<std::uint8_t>(detections.empty() ? 1 : 0));
        }
        return detections.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      });
    for (const auto * node : {"Say", "Announce"}) {
      replace(
        node,
        {BT::InputPort<std::string>("template_key"), BT::InputPort<std::string>("slots"),
          BT::InputPort<std::string>("text")},
        [this](BT::TreeNode & self) {
          const auto key = self.getInput<std::string>("template_key").value_or("");
          m_said.push_back(key + '|' + self.getInput<std::string>("slots").value_or(""));
          return BT::NodeStatus::SUCCESS;
        });
    }
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("vocabulary"),
        BT::InputPort<int>("min_silence_ms"), BT::InputPort<float>("max_utterance_s"),
        BT::OutputPort<std::string>("entity_id"), BT::OutputPort<std::string>("text")},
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
  std::string m_gaze;  // the last mode of the head, and who it follows
  std::string m_gazePerson;

  void replace(
    const std::string & name, const BT::PortsList & ports,
    const BT::SimpleActionNode::TickFunctor & tick)
  {
    m_factory.unregisterBuilder(name);
    m_factory.registerSimpleAction(name, tick, ports);
  }

  BT::Blackboard::Ptr m_blackboard{BT::Blackboard::create()};

private:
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

TEST_F(PeopleTasks, ComparesTheObjectsThatSheSees)
{
  std::string compared;
  replace(
    "ChooseObject",
    {BT::InputPort<std::vector<std::string>>("object_ids"),
      BT::InputPort<std::string>("comparison"), BT::OutputPort<std::string>("display_name")},
    [&compared](BT::TreeNode & self) {
      const auto ids = self.getInput<std::vector<std::string>>("object_ids");
      if (!ids || ids->empty()) {
        return BT::NodeStatus::FAILURE;
      }
      compared = self.getInput<std::string>("comparison").value() + ' ' + ids->front();
      self.setOutput("display_name", ids->front());
      return BT::NodeStatus::SUCCESS;
    });
  const std::string compare{
    "ID=\"CompareObjects\" comparison=\"biggest\" object=\"\" location=\"table\""};
  m_table = [](int) {return std::vector{0.1, 0.5};};
  EXPECT_EQ(run(compare), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(compared, "biggest coke");
  EXPECT_EQ(m_said.back(), "compare.result|comparison=biggest;location=hallway;object=coke");
}

TEST_F(PeopleTasks, ComparingNothingFails)
{
  m_table = [](int) {return std::vector<double>{};};
  EXPECT_EQ(
    run("ID=\"CompareObjects\" comparison=\"biggest\" object=\"\" location=\"table\""),
    BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_said.back(), "compare.unknown|comparison=biggest;location=hallway");
}

/// The pick_and_place mission: a coke on the dining table, nothing on the work desk and a
/// cabinet with two shelves, at 0.5 and 1.0 m, with another coke on the high one.
class PickAndPlace : public PeopleTasks
{
protected:
  PickAndPlace()
  {
    using Point = geometry_msgs::msg::PointStamped;
    using Strings = std::vector<std::string>;
    m_factory.clearSubstitutionRules();
    for (const auto * node :
      {"PrepareSkill", "ReleaseSkill", "MoveToNamedPose", "NavigateTo", "Sleep", "WaitForDoor"})
    {
      m_factory.addSubstitutionRule("*" + std::string{node} + "*", BT::TestNodeConfig{});
    }
    replace(
      "ResolveLocation",
      {BT::InputPort<std::string>("spoken"), BT::InputPort<std::string>("kind"),
        BT::OutputPort<std::string>("display_name"), BT::OutputPort<Strings>("shelves"),
        BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose"), BT::OutputPort<Point>("surface"),
        BT::OutputPort<std::string>("location_class"), BT::OutputPort<std::string>("entity_id")},
      [this](BT::TreeNode & self) {
        m_place = self.getInput<std::string>("spoken").value();
        Point surface;
        surface.point.z = m_place == "low" ? 0.5 : 1.0;
        self.setOutput("surface", surface);
        self.setOutput("display_name", m_place);
        self.setOutput("shelves", Strings{"low", "high"});
        self.setOutput(
          "location_class", std::string{m_place == "trash_bin" ? "container" :
            m_place == "dishwasher" ? "appliance" : "shelf"});
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "DetectObjects",
      {BT::InputPort<std::string>("queries"),
        BT::OutputPort<std::vector<Detection>>("detections"),
        BT::OutputPort<std::uint8_t>("code")},
      [this](BT::TreeNode & self) {
        const bool isShelf = m_place == "low" || m_place == "high";
        if (isShelf && !m_seesShelves) {
          return BT::NodeStatus::FAILURE;
        }
        self.setOutput("code", static_cast<std::uint8_t>(m_place == "work_desk" ? 1 : 0));
        if (m_place == "work_desk") {
          return BT::NodeStatus::FAILURE;
        }
        std::vector<Detection> detections(1);  // both shelves are in the image
        detections.front().detection.bbox.center.position.z = 1.06;
        auto & type = detections.front().detection.results.emplace_back().hypothesis;
        // In the shade of the high shelf it looks like something else.
        type.class_id = m_place == "high" ? "crackers" : "coke";
        type.score = m_place == "high" ? 0.4 : 0.8;
        for (const auto & id : m_place == "dining_table" ? m_more : Strings{}) {
          auto other = detections.back();
          other.detection.bbox.center.position.x += 0.2;
          other.detection.results.front().hypothesis.class_id = id;
          detections.push_back(other);
        }
        self.setOutput("detections", detections);
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "UpdateObject",
      {BT::InputPort<std::string>("object"), BT::InputPort<std::string>("state"),
        BT::InputPort<std::string>("owner")},
      [this](BT::TreeNode & self) {
        m_seen.push_back(
          self.getInput<std::string>("object").value() + " at " +
          self.getInput<std::string>("owner").value());
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "GetDestination",
      {BT::InputPort<std::string>("object"), BT::OutputPort<std::string>("object_name"),
        BT::OutputPort<std::string>("location"), BT::OutputPort<std::string>("location_name"),
        BT::OutputPort<std::string>("within_reach"), BT::OutputPort<std::string>("similar")},
      [this](BT::TreeNode & self) {
        self.setOutput("object_name", self.getInput<std::string>("object").value());
        self.setOutput("location", m_destination);
        self.setOutput("within_reach", m_destination);
        self.setOutput("location_name", std::string{"high shelf"});
        self.setOutput("similar", std::string{"drinks"});
        return BT::NodeStatus::SUCCESS;
      });
    const auto moves = [this](char letter, const std::string & script) {
        BT::TestNodeConfig config;
        config.success_script = script;
        config.complete_func = [this, letter] {
            m_moves += letter;
            return BT::NodeStatus::SUCCESS;
          };
        return config;
      };
    // She only finds it on the table where she saw it.
    m_factory.addSubstitutionRule(
      "*TakeObject*", moves(
        'T', "taken := from == 'dining_table' ? id : ''; "
        "arm_used := arm == '' ? 'left_arm' : arm"));
    m_factory.addSubstitutionRule("*LeaveObject*", moves('L', ""));
  }

  BT::NodeStatus runMission()
  {
    return m_factory.createTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "pick_and_place.xml", m_blackboard)
           .tickWhileRunning();
  }

  bool m_seesShelves{true};
  std::string m_destination{"high"};  // of the coke
  std::vector<std::string> m_more;  // objects on the dining table, besides the coke
  std::string m_moves;  // T for each object that she takes and L for each one that she leaves
  std::vector<std::string> m_seen;

private:
  std::string m_place;  // the last one she asked for
};

TEST_F(PickAndPlace, TellsWhatEachObjectIsAndWhereItGoes)
{
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_seen, (std::vector<std::string>{"coke at dining_table", "coke at high"}));
  EXPECT_EQ(std::ranges::count(m_said, "object.found|object=coke"), 1);
  EXPECT_EQ(
    std::ranges::count(m_said, "tidy.similar|object=coke;location=high shelf;similar=drinks"), 1);
  EXPECT_EQ(m_said.back(), "plan.done|");
  EXPECT_EQ(m_moves, "TL");
}

TEST_F(PickAndPlace, TakesTwoObjectsInEachTrip)
{
  m_more = {"sugar", "chips"};
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_moves, "TTLLTL");
}

TEST_F(PickAndPlace, PutsAwayWhatGoesInTheCabinetOrInTheTrash)
{
  m_destination = "trash_bin";
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_moves, "TL");

  m_destination = "dishwasher";  // not yet
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_moves, "TL");
}

TEST_F(PickAndPlace, WithoutSeeingTheShelvesSheDoesNotGuess)
{
  m_seesShelves = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(std::ranges::count(m_said, "look.failed|"), 1);
  EXPECT_TRUE(
    std::ranges::none_of(m_said, [](const auto & text) {return text.starts_with("tidy.");}));
}

TEST_F(PeopleTasks, SaysTheGestureAndThePoseOfAPerson)
{
  const auto describe = [this](const std::string & trait) {
      return run(
        "ID=\"DescribePerson\" trait=\"" + trait + "\" location=\"desk\" listener=\"\"");
    };
  auto person = personAt(3.0, Person::GESTURE_WAVING);
  person.posture = Person::POSTURE_SITTING;
  // Somebody else is closer from the second look on: it is still the first one.
  m_see = [&person](int look) {
      return look == 0 ? std::vector{person} : std::vector{personAt(1.0), person};
    };
  EXPECT_EQ(describe("gesture"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "person.trait|trait=gesture;location=desk;value=waving");
  m_see = [&person](int) {return std::vector{person};};
  EXPECT_EQ(describe("pose"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "person.trait|trait=pose;location=desk;value=sitting");
}

TEST_F(PeopleTasks, NoGestureIsAnAnswerButNoPoseIsNot)
{
  m_see = [](int) {return std::vector{personAt(3.0)};};
  EXPECT_EQ(
    run("ID=\"DescribePerson\" trait=\"gesture\" location=\"desk\" listener=\"\""),
    BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(m_said.back().starts_with("person.no_gesture|"));
  EXPECT_EQ(
    run("ID=\"DescribePerson\" trait=\"pose\" location=\"desk\" listener=\"\""),
    BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_said.back(), "person.unclear|");
}

TEST_F(PeopleTasks, AsksTheNameAndTellsItToTheListener)
{
  m_see = [](int) {return std::vector{personAt(3.0)};};
  replace(
    "Listen",
    {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("vocabulary"),
      BT::InputPort<int>("min_silence_ms"), BT::InputPort<float>("max_utterance_s"),
      BT::OutputPort<std::string>("text"), BT::OutputPort<std::string>("entity_id")},
    [](BT::TreeNode & self) {
      self.setOutput("entity_id", std::string{"Jane"});
      return BT::NodeStatus::SUCCESS;
    });
  EXPECT_EQ(
    run("ID=\"DescribePerson\" trait=\"name\" location=\"entrance\" listener=\"desk\""),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "person.trait|trait=name;location=entrance;value=Jane");
  EXPECT_NE(m_gaze, "look_along_path") << "she looks at the listener";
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

/// Looking at the face she would not see a table on the way: the laser only sees its legs.
TEST_F(PeopleTasks, LooksAtThePathAndThenFollowsThePersonAgain)
{
  m_see = [](int look) {
      auto person = personAt(2.0);
      person.track_id = look == 0 ? 1 : 7;  // out of sight on the way, it gets another one
      return std::vector{person};
    };
  std::vector<std::string> gazes;  // at the end of each trip
  BT::TestNodeConfig navigate;
  navigate.async_delay = std::chrono::milliseconds{50};
  navigate.complete_func = [this, &gazes] {
      gazes.push_back(m_gaze + m_gazePerson);
      return BT::NodeStatus::SUCCESS;
    };
  m_factory.addSubstitutionRule("*NavigateTo*", navigate);
  EXPECT_EQ(
    run("ID=\"GuidePerson\" person=\"\" source=\"\" destination=\"hallway\""),
    BT::NodeStatus::SUCCESS);
  ASSERT_GE(gazes.size(), 2U);
  EXPECT_EQ(gazes[0], "look_along_path");
  EXPECT_EQ(gazes[1], "guide7");
}

TEST_F(PeopleTasks, TurnsToThePersonIfThereIsNoWay)
{
  m_see = [](int) {return std::vector{personAt(3.0)};};
  int trips{0};
  BT::TestNodeConfig navigate;
  navigate.complete_func = [&trips] {
      return ++trips == 1 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
  m_factory.addSubstitutionRule("*NavigateTo*", navigate);
  EXPECT_EQ(run("ID=\"FindPerson\" person=\"\" location=\"\""), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(trips, 2);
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

/// The Task FollowPerson with a Skill that follows until it is halted or loses the person.
class FollowTask : public PeopleTasks
{
protected:
  class FollowBehind : public BT::StatefulActionNode
  {
public:
    FollowBehind(
      const std::string & name, const BT::NodeConfig & config, int * follows, const int * losses)
    : StatefulActionNode{name, config}, m_follows{follows}, m_losses{losses} {}

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<std::string>("person_id"), BT::OutputPort<std::string>("following"),
        BT::OutputPort<bool>("is_in_sight")};
    }
    BT::NodeStatus onStart() override
    {
      setOutput("following", std::string{"8"});
      return ++*m_follows <= *m_losses ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
    void onHalted() override {}

private:
    int * m_follows;
    const int * m_losses;
  };

  FollowTask()
  {
    m_see = [](int) {return std::vector{personAt(2.0)};};
    m_factory.unregisterBuilder("FollowBehind");
    m_factory.registerNodeType<FollowBehind>("FollowBehind", &m_follows, &m_losses);
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::InputPort<float>("timeout_s"),
        BT::OutputPort<std::string>("entity_id"), BT::InputPort<int>("min_silence_ms"),
        BT::InputPort<float>("max_utterance_s"), BT::OutputPort<std::string>("text")},
      [this](BT::TreeNode & self) {
        self.setOutput("text", m_words.empty() ? std::string{} : m_words.front());
        if (m_words.size() > 1) {
          m_words.erase(m_words.begin());
        }
        return BT::NodeStatus::SUCCESS;
      });
  }

  int m_follows{0};
  int m_losses{0};  // how many times she loses the person
  std::vector<std::string> m_words;  // what she hears; the last one, forever
};

TEST_F(FollowTask, FollowsUntilThePersonSaysStop)
{
  m_words = {"nice weather", "you can stop here"};
  EXPECT_EQ(
    run("ID=\"FollowPerson\" person=\"\" source=\"\" destination=\"\""),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_follows, 1);
  EXPECT_EQ(m_gaze + m_gazePerson, "track_person8");  // who the Skill follows now
  EXPECT_EQ(m_said, (std::vector<std::string>{"follow.start|", "follow.arrived|"}));
}

TEST_F(FollowTask, StopsAtTheDestination)
{
  m_factory.registerSimpleAction(
    "PlaceAtTheOrigin", [](BT::TreeNode & self) {
      self.setOutput("pose", geometry_msgs::msg::PoseStamped{});
      return BT::NodeStatus::SUCCESS;
    },
    {BT::InputPort<std::string>("spoken"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::OutputPort<std::string>("display_name")});
  m_factory.addSubstitutionRule("*ResolveLocation*", std::string{"PlaceAtTheOrigin"});
  EXPECT_EQ(
    run("ID=\"FollowPerson\" person=\"\" source=\"\" destination=\"hallway\""),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.back(), "follow.arrived|");
}

TEST_F(FollowTask, AsksThePersonToComeBackTwiceAtMost)
{
  const std::string follow{"ID=\"FollowPerson\" person=\"\" source=\"\" destination=\"\""};
  m_losses = 2;
  m_words = {"stop"};
  EXPECT_EQ(run(follow), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(
    m_said, (std::vector<std::string>{
    "follow.start|", "follow.wait|", "follow.wait|", "follow.arrived|"}));

  m_losses = 100;
  EXPECT_EQ(run(follow), BT::NodeStatus::FAILURE);
  EXPECT_EQ(m_follows, 6);
  EXPECT_EQ(m_said.back(), "follow.lost|");
}

/// Guiding somebody, the place changes on the way: the person is still behind her.
TEST_F(PeopleTasks, DoesNotLookAgainForWhoComesWithHer)
{
  const auto guide = [](const std::string & person) {
      return "ID=\"GuidePerson\" person=\"" + person + "\" source=\"\" destination=\"hallway\"";
    };
  m_see = [](int) {return std::vector{personAt(2.0)};};
  int trips{0};
  BT::TestNodeConfig navigate;
  navigate.complete_func = [&trips] {
      ++trips;
      return BT::NodeStatus::SUCCESS;
    };
  m_factory.addSubstitutionRule("*NavigateTo*", navigate);
  EXPECT_EQ(run(guide("")), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(trips, 3);  // to the person, to the place and to turn around
  EXPECT_EQ(m_blackboard->get<std::string>("guided"), "");

  trips = 0;
  m_blackboard->set("guided", std::string{"person  from "});
  EXPECT_EQ(run(guide("")), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(trips, 2);

  trips = 0;
  m_blackboard->set("guided", std::string{"person waving from "});
  EXPECT_EQ(run(guide("")), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(trips, 3);
}

/// Somebody calls so long after each start, in order; after the last one, nobody does.
class FakeCall : public BT::StatefulActionNode
{
public:
  using Delays = std::deque<std::chrono::milliseconds>;

  FakeCall(const std::string & name, const BT::NodeConfig & config, Delays & delays)
  : BT::StatefulActionNode{name, config},
    m_delays{delays}
  {
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus onStart() override
  {
    m_call.reset();
    if (!m_delays.empty()) {
      m_call = std::chrono::steady_clock::now() + m_delays.front();
      m_delays.pop_front();
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    return m_call && std::chrono::steady_clock::now() >= *m_call ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  Delays & m_delays;
  std::optional<std::chrono::steady_clock::time_point> m_call;
};

/// DoPlan with the order "take the coke to the desk". She drives for 200 ms to the coke, takes
/// 200 ms to take it, 200 ms to go to the desk and 200 ms to leave it there, and somebody
/// calls as m_calls says.
class DoPlan : public PeopleTasks
{
protected:
  using Patch = justina_interfaces::msg::ParamPatch;

  DoPlan()
  {
    m_factory.addSubstitutionRule("*Sleep*", "Sleep");
    m_factory.addSubstitutionRule("*CheckSource*", BT::TestNodeConfig{});
    m_factory.addSubstitutionRule("*CheckTable*", BT::TestNodeConfig{});
    m_factory.addSubstitutionRule("*ConfirmPlan*", BT::TestNodeConfig{});
    m_factory.addSubstitutionRule("*SearchPlaces*", lasting(0, "places := 'white_table'"));
    m_factory.addSubstitutionRule(
      "*ResolveTable*", lasting(0, "name := 'it'; to_name := 'it'; class := 'table'"));
    m_factory.addSubstitutionRule("*GoToObject*", lasting(200));
    m_factory.addSubstitutionRule(
      "*LookAndTake*", lasting(200, "object_id := object; arm_used := 'left_arm'"));
    m_factory.addSubstitutionRule("*CarryTo*", lasting(200));
    replace(
      "IsHolding",
      {BT::InputPort<std::string>("object", "", "empty = any"),
        BT::OutputPort<std::string>("arm_used")},
      [this](BT::TreeNode & self) {
        const auto object = self.getInput<std::string>("object").value();
        const auto taken = std::ranges::count_if(
          split(takenObjects(), ','), [&object](const auto & id) {
            return !id.empty() && (object.empty() || id == object);
          });
        const auto left = std::ranges::count_if(
          m_left, [&object](const auto & what) {
            return object.empty() || what.starts_with(object + ' ');
          });
        self.setOutput("arm_used", std::string{"left_arm"});
        return taken > left ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    replace(
      "UpdateObject",
      {BT::InputPort<std::string>("object"), BT::InputPort<std::string>("state"),
        BT::InputPort<std::string>("owner")},
      [this](BT::TreeNode & self) {
        m_left.push_back(
          self.getInput<std::string>("object").value() + " on " +
          self.getInput<std::string>("owner").value());
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "Interpret",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("text"),
        BT::InputPort<justina_executive::Plan>("current_plan"), BT::OutputPort<Patch>("patch"),
        BT::OutputPort<std::uint8_t>("code"), BT::OutputPort<std::string>("explanation")},
      [this](BT::TreeNode & self) {
        EXPECT_EQ(self.getInput<justina_executive::Plan>("current_plan").value(), m_plan);
        auto patch = m_patch;
        if (self.getInput<std::string>("text").value() == "another thing another thing") {
          patch.command_id = m_secondAnswer;  // the question and what she asked after it
        }
        self.setOutput("patch", patch);
        self.setOutput("code", m_code);
        return m_code == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    m_plan[0].task = "BringObject";
    for (const auto & [key, value] : {std::pair{"object", "coke"}, {"destination", "desk"}}) {
      auto & arg = m_plan[0].args.emplace_back();
      arg.key = key;
      arg.value = value;
    }
  }

  static BT::TestNodeConfig lasting(int ms, const std::string & script = "")
  {
    BT::TestNodeConfig config;
    config.async_delay = std::chrono::milliseconds{ms};
    config.success_script = script;
    return config;
  }

  static std::vector<std::string> split(std::string text, char separator)
  {
    std::ranges::replace(text, separator, ' ');
    std::istringstream words{text};
    return {std::istream_iterator<std::string>{words}, {}};
  }

  [[nodiscard]] std::string takenObjects() const {return m_blackboard->get<std::string>("taken");}

  void change(const std::string & parameter, const std::string & from, const std::string & to)
  {
    m_patch.parameter = parameter;
    m_patch.old_value = from;
    m_patch.new_value = to;
  }

  void prepare()
  {
    m_factory.unregisterBuilder("WaitForCall");
    m_factory.registerNodeType<FakeCall>("WaitForCall", std::ref(m_calls));
    auto leave = lasting(200);
    leave.return_status = m_canLeave ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    m_factory.addSubstitutionRule("*PutDown*", leave);
    BT::TestNodeConfig hear;
    hear.complete_func = [this] {
        return m_silences-- > 0 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      };
    hear.success_script = "heard := 'another thing'";
    m_factory.addSubstitutionRule("*HearOrder*", hear);
  }

  BT::NodeStatus run()
  {
    prepare();
    const std::filesystem::path trees{std::filesystem::path{MISSIONS_DIR} / ".."};
    m_factory.registerBehaviorTreeFromFile(trees / "subtrees/do_plan.xml");
    m_blackboard->set("plan", m_plan);
    return m_factory.createTreeFromText(
      "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">"
      "<Sequence><CompilePlan plan=\"{plan}\" tree=\"{tree}\"/>"
      "<SubTree ID=\"DoPlan\" plan=\"{plan}\" tree=\"{tree}\"/></Sequence>"
      "</BehaviorTree></root>", m_blackboard).tickWhileRunning();
  }

  FakeCall::Delays m_calls;
  int m_silences{0};  // how many calls are false alarms, before the real one
  bool m_canLeave{true};
  std::uint8_t m_code{0};
  Patch m_patch;
  std::uint32_t m_secondAnswer{0};  // the order that changes, if she has to ask which one
  justina_executive::Plan m_plan{1};
  std::vector<std::string> m_left;  // what she left and where, in order
};

using Steps = std::vector<std::string>;

TEST_F(DoPlan, NobodyCalls)
{
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk"}));
}

TEST_F(DoPlan, AnotherObjectOnTheWayToTheFirst)
{
  m_calls = {std::chrono::milliseconds{50}};
  change("object", "coke", "chips");
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(takenObjects(), "0,chips,white_table;");
  EXPECT_EQ(m_left, (Steps{"chips on desk"}));
  EXPECT_EQ(m_said.front(), "object.picked|object=chips");  // she did not ask to wait
}

TEST_F(DoPlan, SheFinishesTakingItAndThenPutsItBack)
{
  m_calls = {std::chrono::milliseconds{300}};
  change("object", "coke", "chips");
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_said.front(), "call.wait|");
  EXPECT_EQ(takenObjects(), "0,coke,white_table;0,chips,white_table;");
  EXPECT_EQ(m_left, (Steps{"coke on white_table", "chips on desk"}));
}

TEST_F(DoPlan, WithTheObjectInTheHandSheGoesToTheNewPlace)
{
  m_calls = {std::chrono::milliseconds{500}};
  change("destination", "desk", "shelf");
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(takenObjects(), "0,coke,white_table;");
  EXPECT_EQ(m_left, (Steps{"coke on shelf"}));
}

TEST_F(DoPlan, ACallWhileSheLeavesItIsNotTooLate)
{
  m_calls = {std::chrono::milliseconds{700}};
  change("destination", "desk", "shelf");
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "coke on shelf"}));
}

TEST_F(DoPlan, GoesOnIfNobodySpeaks)
{
  m_calls = {std::chrono::milliseconds{500}};
  m_silences = 1;
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(std::ranges::count(m_said, "change.none|"), 1);
  EXPECT_EQ(m_left, (Steps{"coke on desk"}));
}

TEST_F(DoPlan, AfterAFalseAlarmSheStillHearsTheReferee)
{
  // The coke is in her hand in the first call, and on the way to the desk in the second.
  m_calls = {std::chrono::milliseconds{500}, std::chrono::milliseconds{100}};
  m_silences = 1;
  change("object", "coke", "chips");
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(std::ranges::count(m_said, "change.none|"), 1);
  EXPECT_EQ(takenObjects(), "0,coke,white_table;0,chips,white_table;");
  EXPECT_EQ(m_left, (Steps{"coke on white_table", "chips on desk"}));
}

TEST_F(DoPlan, AFalseAlarmDoesNotHideThatThePlanFails)
{
  m_calls = {std::chrono::milliseconds{50}};
  m_silences = 1;
  m_canLeave = false;
  EXPECT_EQ(run(), BT::NodeStatus::FAILURE);
}

TEST_F(DoPlan, GoesOnIfSheDoesNotUnderstand)
{
  m_calls = {std::chrono::milliseconds{50}};
  m_code = 3;
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(std::ranges::count(m_said, "ask.repeat|"), 3);
  EXPECT_EQ(m_left, (Steps{"coke on desk"}));
}

TEST_F(DoPlan, FailsLikeThePlan)
{
  m_canLeave = false;
  EXPECT_EQ(run(), BT::NodeStatus::FAILURE);
}

/// The gpsr mission without Skills. The test says which code Interpret gives to each order
/// (0 a plan, 1 something that she cannot do, 5 that the person needs nothing else) and
/// what the person answers.
class Gpsr : public PeopleTasks
{
protected:
  Gpsr()
  {
    replace(
      "Interpret",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("text"),
        BT::InputPort<std::string>("current_plan"), BT::OutputPort<std::string>("plan"),
        BT::OutputPort<justina_interfaces::msg::ParamPatch>("patch"),
        BT::OutputPort<std::uint8_t>("code"), BT::OutputPort<std::string>("explanation")},
      [this](BT::TreeNode & self) {
        const auto code = m_orders < m_codes.size() ? m_codes[m_orders] : std::uint8_t{0};
        ++m_orders;
        self.setOutput("code", code);
        return code == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    replace(
      "CompilePlan",
      {BT::InputPort<std::string>("plan"), BT::OutputPort<std::string>("checks"),
        BT::OutputPort<std::string>("tree"), BT::OutputPort<std::string>("summary"),
        BT::OutputPort<std::uint8_t>("code"), BT::OutputPort<std::string>("explanation")},
      [](BT::TreeNode & self) {
        self.setOutput("checks", std::string{"checks"});
        self.setOutput("tree", std::string{"plan"});
        return BT::NodeStatus::SUCCESS;
      });
    m_factory.addSubstitutionRule("*ConfirmPlan*", BT::TestNodeConfig{});
    replace(
      "RunPlan", {BT::InputPort<std::string>("tree")}, [this](BT::TreeNode & self) {
        if (self.getInput<std::string>("tree").value() == "checks") {
          return BT::NodeStatus::SUCCESS;
        }
        ++m_plans;
        return m_plans == m_failedPlan ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      });
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("vocabulary"),
        BT::InputPort<int>("min_silence_ms"), BT::InputPort<float>("max_utterance_s"),
        BT::InputPort<float>("timeout_s"), BT::OutputPort<std::string>("text"),
        BT::OutputPort<std::string>("entity_id"), BT::OutputPort<std::uint8_t>("code")},
      [this](BT::TreeNode & self) {
        if (m_silences > 0) {
          --m_silences;
          self.setOutput("code", std::uint8_t{1});
          return BT::NodeStatus::FAILURE;
        }
        self.setOutput("code", std::uint8_t{0});
        self.setOutput("text", std::string{"an order"});
        self.setOutput("entity_id", m_answer);
        return BT::NodeStatus::SUCCESS;
      });
    m_tree = m_factory.createTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "gpsr.xml", m_blackboard);
  }

  /// Runs the same tree as the executive does: built once.
  BT::NodeStatus runMission()
  {
    m_orders = 0;
    m_plans = 0;
    m_said.clear();
    return m_tree.tickWhileRunning();
  }

  [[nodiscard]] auto times(const std::string & key) const
  {
    return std::ranges::count_if(
      m_said, [&key](const auto & said) {return said.starts_with(key + '|');});
  }

  std::vector<std::uint8_t> m_codes;
  std::string m_answer{"yes"};
  int m_silences{0};  // how many times nobody speaks, before the first order
  int m_failedPlan{0};  // from 1; 0 is none
  std::size_t m_orders{0};
  int m_plans{0};

private:
  BT::Tree m_tree;
};

TEST_F(Gpsr, DoesThreeOrdersAndComesBack)
{
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(m_plans, 3);
    EXPECT_EQ(times("plan.done"), 3);
    EXPECT_EQ(times("plan.goto"), 4);  // to the instruction point
    EXPECT_EQ(m_said.back(), "orders.done|");
  }
}

TEST_F(Gpsr, EndsIfThePersonNeedsNothingElse)
{
  m_codes = {0, 5};
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(m_plans, 1);
    EXPECT_EQ(times("ask.order"), 2);
    EXPECT_EQ(m_said.back(), "orders.done|");
  }
}

TEST_F(Gpsr, GoesOnIfItWasNotTheEnd)
{
  m_codes = {5};
  m_answer = "no";
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("ask.finished"), 1);
  EXPECT_EQ(m_plans, 3);
}

TEST_F(Gpsr, SilenceOnlyMakesHerAskAgain)
{
  m_silences = 5;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("ask.order"), 8);
  EXPECT_EQ(times("ask.repeat"), 0);
  EXPECT_EQ(m_plans, 3);
}

TEST_F(Gpsr, AMinuteOfSilenceIsATry)
{
  m_silences = 18;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("ask.repeat"), 3);
  EXPECT_EQ(times("ask.other_operator"), 1);
  EXPECT_EQ(m_plans, 3);
}

TEST_F(Gpsr, AFailedPlanDoesNotStopTheOthers)
{
  m_failedPlan = 1;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("plan.failed"), 1);
  EXPECT_EQ(times("plan.done"), 2);
  EXPECT_EQ(times("plan.goto"), 4);
}

TEST_F(Gpsr, AsksForAnotherOperatorAndThenSkipsTheOrder)
{
  m_codes = {1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0};
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("ask.other_operator"), 2);
  EXPECT_EQ(times("plan.skipped"), 1);
  EXPECT_EQ(m_plans, 2);
}

/// The gpsr_together mission with its real plans. The test says the plan of each order; without
/// one, she does not understand it.
class GpsrTogether : public PeopleTasks
{
protected:
  using Plan = justina_executive::Plan;

  GpsrTogether()
  {
    replace(
      "Interpret",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("text"),
        BT::InputPort<Plan>("current_plan"), BT::OutputPort<Plan>("plan"),
        BT::OutputPort<justina_interfaces::msg::ParamPatch>("patch"),
        BT::OutputPort<std::string>("answer"), BT::OutputPort<std::uint8_t>("code"),
        BT::OutputPort<std::string>("explanation")},
      [this](BT::TreeNode & self) {
        if (self.getInput<std::string>("mode").value_or("") == "answer") {
          self.setOutput("answer", "answer to " + self.getInput<std::string>("text").value());
          return BT::NodeStatus::SUCCESS;
        }
        const auto plan = m_heard < m_orders.size() ? m_orders[m_heard] : Plan{};
        ++m_heard;
        self.setOutput("plan", plan);
        self.setOutput("code", static_cast<std::uint8_t>(plan.empty() ? 1 : 0));
        return plan.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
      });
    for (const auto * node : {"Say", "Announce"}) {
      replace(
        node,
        {BT::InputPort<std::string>("template_key"), BT::InputPort<std::string>("slots"),
          BT::InputPort<std::string>("text")},
        [this](BT::TreeNode & self) {
          const auto text = self.getInput<std::string>("text").value_or("");
          m_said.push_back(
            text.empty() ? self.getInput<std::string>("template_key").value_or("") + '|' +
            self.getInput<std::string>("slots").value_or("") : text);
          return BT::NodeStatus::SUCCESS;
        });
    }
    replace(
      "PlaceOnALine",
      {BT::InputPort<std::string>("spoken"), BT::InputPort<std::string>("kind"),
        BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose"),
        BT::OutputPort<geometry_msgs::msg::PointStamped>("surface"),
        BT::OutputPort<std::string>("entity_id"), BT::OutputPort<std::string>("display_name"),
        BT::OutputPort<std::vector<std::string>>("shelves"),
        BT::OutputPort<std::string>("location_class")},
      [this](BT::TreeNode & self) {
        const auto place = self.getInput<std::string>("spoken").value();
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = m_places[place];
        self.setOutput("pose", pose);
        self.setOutput("entity_id", place);
        self.setOutput("display_name", place);
        return BT::NodeStatus::SUCCESS;
      });
    m_factory.addSubstitutionRule("*ResolveLocation*", std::string{"PlaceOnALine"});
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("vocabulary"),
        BT::InputPort<int>("min_silence_ms"), BT::InputPort<float>("max_utterance_s"),
        BT::InputPort<float>("timeout_s"), BT::OutputPort<std::string>("text"),
        BT::OutputPort<std::string>("entity_id"), BT::OutputPort<std::uint8_t>("code")},
      [](BT::TreeNode & self) {
        self.setOutput("code", std::uint8_t{0});
        self.setOutput("text", std::string{"an order"});
        self.setOutput("entity_id", std::string{"yes"});
        return BT::NodeStatus::SUCCESS;
      });
    m_see = [](int) {return std::vector<Person>{personAt(1.0)};};
    m_table = [](int) {return std::vector<double>{};};
  }

  static justina_interfaces::msg::PlannedTask taskOf(
    const std::string & name, const std::vector<std::pair<std::string, std::string>> & args)
  {
    justina_interfaces::msg::PlannedTask task;
    task.task = name;
    for (const auto & [key, value] : args) {
      auto & arg = task.args.emplace_back();
      arg.key = key;
      arg.value = value;
    }
    return task;
  }

  /// What she says from the first drive of the orders on.
  std::vector<std::string> runMission()
  {
    EXPECT_EQ(
      m_factory.createTreeFromFile(
        std::filesystem::path{MISSIONS_DIR} / "gpsr_together.xml", m_blackboard)
      .tickWhileRunning(), BT::NodeStatus::SUCCESS);
    const auto start = std::ranges::find(m_said, "plan.confirmed|");
    return {start == m_said.end() ? start : start + 1, m_said.end()};
  }

  std::vector<Plan> m_orders;
  std::map<std::string, double> m_places;  // x; the others are at 0, like the operator

private:
  std::size_t m_heard{0};
};

TEST_F(GpsrTogether, ComesBackOnceAndThenTellsEverything)
{
  m_orders = {
    {taskOf("CountPeople", {{"location", "hallway"}})},
    {taskOf("GiveInformation", {{"information", "what's the time"}})},
    {taskOf("GoTo", {{"location", "desk"}})}};
  EXPECT_EQ(
    runMission(), (std::vector<std::string>{
    "plan.goto|location=hallway", "plan.goto|location=desk", "nav.arrived|location=desk",
    "plan.goto|location=instruction_point",
    "count.result|what=people ;location=hallway;count=1", "answer to what's the time",
    "orders.done|"}));
}

TEST_F(GpsrTogether, InterleavesTheOrdersOnTheWay)
{
  // On a line, and she starts at 0.
  m_places = {{"hallway", 1.0}, {"desk", 2.0}, {"shelf", 3.0}, {"fridge", 4.0}};
  m_orders = {
    {taskOf("GoTo", {{"location", "hallway"}}), taskOf("GoTo", {{"location", "shelf"}})},
    {taskOf("GoTo", {{"location", "desk"}}), taskOf("GoTo", {{"location", "fridge"}})}};
  std::vector<std::string> places;
  for (const auto & text : runMission()) {
    if (text.starts_with("nav.arrived|location=")) {
      places.push_back(text.substr(text.find('=') + 1));
    }
  }
  EXPECT_EQ(places, (std::vector<std::string>{"hallway", "desk", "shelf", "fridge"}));
}

TEST_F(GpsrTogether, LeavesOnlyTheOrderThatFails)
{
  m_orders = {
    {taskOf("CompareObjects", {{"comparison", "biggest"}, {"location", "shelf"}}),
      taskOf("GoTo", {{"location", "fridge"}})},
    {taskOf("GoTo", {{"location", "desk"}})},
    {taskOf("CountPeople", {{"location", "hallway"}})}};
  EXPECT_EQ(
    runMission(), (std::vector<std::string>{
    "plan.goto|location=shelf", "plan.goto|location=desk", "nav.arrived|location=desk",
    "plan.goto|location=hallway", "plan.goto|location=instruction_point",
    "compare.unknown|comparison=biggest;location=shelf",
    "order.failed|plan=find the biggest one at the shelf and come back to tell you, and then "
    "go to the fridge",
    "count.result|what=people ;location=hallway;count=1", "orders.done|"}));
}

TEST_F(GpsrTogether, DoesTheOrdersThatSheUnderstands)
{
  // She tries three times with each of two operators.
  m_orders = {{}, {}, {}, {}, {}, {}, {taskOf("GoTo", {{"location", "desk"}})}};
  EXPECT_EQ(
    runMission(), (std::vector<std::string>{
    "plan.goto|location=desk", "nav.arrived|location=desk",
    "plan.goto|location=instruction_point", "orders.done|"}));
  EXPECT_EQ(std::ranges::count(m_said, "plan.skipped|"), 2);
}

TEST_F(GpsrTogether, WithoutOrdersSheDoesNotMove)
{
  EXPECT_TRUE(runMission().empty());
  EXPECT_EQ(m_said.back(), "orders.done|");
}

/// The orders of gpsr_together, with somebody who calls on the way. Without the places on the
/// map, she does them in the order that she heard them.
class DoTogether : public DoPlan
{
protected:
  DoTogether()
  {
    m_plan = {bring("coke", "desk", 1), bring("apple", "desk", 2)};
    m_blackboard->set("is_together", true);
    m_blackboard->set("reports", std::string{});
  }

  static justina_interfaces::msg::PlannedTask bring(
    const std::string & object, const std::string & destination, std::uint32_t order)
  {
    justina_interfaces::msg::PlannedTask task;
    task.task = "BringObject";
    task.command_id = order;
    for (const auto & [key, value] : {std::pair{"object", object}, {"destination", destination}}) {
      auto & arg = task.args.emplace_back();
      arg.key = key;
      arg.value = value;
    }
    return task;
  }

  BT::NodeStatus runTogether(double minutes = 7.0)
  {
    prepare();
    m_factory.registerBehaviorTreeFromFile(
      std::filesystem::path{MISSIONS_DIR} / "../subtrees/do_together.xml");
    m_blackboard->set("orders", m_plan);
    m_blackboard->set("minutes", minutes);
    return m_factory.createTreeFromText(
      "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">"
      "<Sequence><StartClock minutes=\"{minutes}\" deadline=\"{@deadline}\"/>"
      "<SubTree ID=\"DoTogether\" orders=\"{orders}\"/></Sequence>"
      "</BehaviorTree></root>", m_blackboard).tickWhileRunning();
  }

  [[nodiscard]] std::string reports() const {return m_blackboard->get<std::string>("reports");}
};

TEST_F(DoTogether, NobodyCalls)
{
  EXPECT_EQ(runTogether(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "apple on desk"}));
  EXPECT_EQ(reports(), "");
}

TEST_F(DoTogether, TheChangeIsOnlyForTheOrderThatThePersonSays)
{
  change("destination", "desk", "shelf");
  m_patch.command_id = 2;
  m_calls = {std::chrono::milliseconds{100}};
  EXPECT_EQ(runTogether(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "apple on shelf"}));
}

TEST_F(DoTogether, SheAsksWhichOrderChanges)
{
  change("destination", "desk", "shelf");
  m_secondAnswer = 2;
  m_calls = {std::chrono::milliseconds{100}};
  EXPECT_EQ(runTogether(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "apple on shelf"}));
}

TEST_F(DoTogether, WithoutKnowingWhichOneNothingChanges)
{
  change("destination", "desk", "shelf");
  m_calls = {std::chrono::milliseconds{100}};
  EXPECT_EQ(runTogether(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "apple on desk"}));
}

TEST_F(DoTogether, AFalseAlarmWithTheObjectInTheHand)
{
  m_silences = 1;
  m_calls = {std::chrono::milliseconds{500}};
  EXPECT_EQ(runTogether(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_left, (Steps{"coke on desk", "apple on desk"}));
}

TEST_F(DoTogether, WithoutTimeSheSaysWhatSheDidNotDo)
{
  EXPECT_EQ(runTogether(1.0), BT::NodeStatus::SUCCESS);  // BringObject takes 70 s
  EXPECT_TRUE(m_left.empty());
  EXPECT_EQ(
    reports(), "order.no_time>plan=take the coke to the desk|"
    "order.no_time>plan=take the apple to the desk|");
}

class Hri : public PeopleTasks
{
protected:
  using Point = geometry_msgs::msg::PointStamped;

  Hri()
  {
    m_factory.addSubstitutionRule("*ForgetPeople*", BT::TestNodeConfig{});
    m_see = [](int) {
        auto person = personAt(1.0);
        person.posture = Person::POSTURE_STANDING;
        return std::vector{person};
      };
    // The rest of Follow has its own tests.
    m_factory.addSubstitutionRule("*FollowToTheEnd*", BT::TestNodeConfig{});
    m_factory.addSubstitutionRule("*BackUp*", BT::TestNodeConfig{});
    replace(
      "Handover",
      {BT::InputPort<std::string>("direction"), BT::OutputPort<std::string>("step")},
      [this](BT::TreeNode & self) {
        const auto direction = self.getInput<std::string>("direction").value();
        if (direction == "receive" && !m_hasBag) {
          return BT::NodeStatus::FAILURE;
        }
        m_handovers.push_back(direction);
        self.setOutput("step", std::string{"close"});
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "DetectSound",
      {BT::InputPort<std::string>("sound_class"), BT::InputPort<float>("timeout_s")},
      [this](BT::TreeNode &) {
        return m_hasDoorbell ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    replace(
      "RememberPerson",
      {BT::InputPort<std::string>("person_name"),
        BT::InputPort<std::vector<float>>("face_embedding"), BT::InputPort<std::string>("role"),
        BT::InputPort<std::string>("favorite_drink"), BT::InputPort<std::string>("description")},
      [this](BT::TreeNode & self) {
        m_known.push_back(self.getInput<std::string>("person_name").value());
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "PerceivePlacement",
      {BT::InputPort<std::string>("mode"), BT::OutputPort<Point>("position")},
      [this](BT::TreeNode & self) {
        self.setOutput("position", Point{});
        return m_hasSeats ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    replace(
      "Listen",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("vocabulary"),
        BT::OutputPort<std::string>("entity_id")},
      [this](BT::TreeNode & self) {
        const bool isName = self.getInput<std::string>("vocabulary").value() == "guests";
        m_guests += isName && m_canHear ? 1 : 0;
        const bool isFirst = m_guests == 1;
        const std::string name{isFirst ? "Emma" : "Liam"};
        const std::string drink{isFirst ? "milk" : "tea"};
        self.setOutput("entity_id", !m_canHear ? std::string{} : isName ? name : drink);
        return m_canHear ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      });
    replace(
      "PerceivePeople",
      {BT::InputPort<std::string>("mode"), BT::InputPort<std::string>("who"),
        BT::InputPort<std::string>("track_id"), BT::InputPort<float>("timeout_s"),
        BT::InputPort<bool>("want_attributes"), BT::OutputPort<std::string>("person_id"),
        BT::OutputPort<std::vector<Person>>("people"),
        BT::OutputPort<sensor_msgs::msg::Image>("photo"),
        BT::OutputPort<std::vector<float>>("face_embedding")},
      [this](BT::TreeNode & self) {return perceive(self);});
    replace(
      "AskImage",
      {BT::InputPort<sensor_msgs::msg::Image>("image"), BT::InputPort<std::string>("question"),
        BT::OutputPort<std::string>("answer")},
      [this](BT::TreeNode & self) {
        if (!m_canDescribe || !self.getInput<sensor_msgs::msg::Image>("image")) {
          return BT::NodeStatus::FAILURE;
        }
        self.setOutput("answer", std::string{"a red shirt"});
        return BT::NodeStatus::SUCCESS;
      });
    replace(
      "Say",
      {BT::InputPort<std::string>("template_key"), BT::InputPort<std::string>("slots")},
      [this](BT::TreeNode & self) {
        const auto key = self.getInput<std::string>("template_key").value();
        const auto slots = self.getInput<std::string>("slots").value_or("");
        m_said.push_back(key + '|' + slots);
        if (key == "guest.introduce") {
          m_introductions.push_back(m_gazePerson + '|' + slots);
        }
        return BT::NodeStatus::SUCCESS;
      });
  }

  BT::NodeStatus runMission()
  {
    if (!m_tree.rootNode()) {
      m_tree = m_factory.createTreeFromFile(
        std::filesystem::path{MISSIONS_DIR} / "hri.xml", m_blackboard);
    }
    return m_tree.tickWhileRunning();
  }

  [[nodiscard]] auto times(const std::string & phrase) const
  {
    return std::ranges::count(m_said, phrase);
  }

  int m_guests{0};  // who have told her their name so far
  bool m_canHear{true};
  bool m_hasDoorbell{true};
  bool m_hasSeats{true};
  bool m_canDescribe{true};
  bool m_hasBag{true};
  std::vector<std::string> m_handovers;
  std::vector<std::string> m_known;
  std::vector<std::string> m_introductions;  // who she was looking at, and what she said

private:
  BT::NodeStatus perceive(BT::TreeNode & self)
  {
    const auto mode = self.getInput<std::string>("mode").value();
    if (mode == "match") {
      const auto who = self.getInput<std::string>("who").value();
      self.setOutput("person_id", who);
      return std::ranges::count(m_known, who) > 0 ? BT::NodeStatus::SUCCESS :
             BT::NodeStatus::FAILURE;
    }
    if (mode == "register") {
      self.setOutput("face_embedding", std::vector<float>{1.0F});
    } else if (mode == "photo") {
      self.setOutput("photo", sensor_msgs::msg::Image{});
    } else {
      const auto people = m_see(0);
      self.setOutput("people", people);
      return people.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::Tree m_tree;
};

TEST_F(Hri, IntroducesTheGuestsLookingAtWhoListens)
{
  const std::vector<std::string> expected{
    "first_guest|listener=Emma;name=Liam;drink=tea",
    "second_guest|listener=Liam;name=Emma;drink=milk"};
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_introductions, expected);
  EXPECT_EQ(times("guest.describe|name=Emma;description=a red shirt"), 1);
  EXPECT_EQ(times("guest.doorbell|"), 2);
  EXPECT_EQ(times("guest.seat|name=Emma"), 1);
  EXPECT_EQ(times("guest.seat|name=Liam"), 1);
}

TEST_F(Hri, RunsAgainWithGuestsInTheSamePlace)
{
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  m_guests = 0;
  m_introductions.clear();
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_introductions.size(), 2U);
}

TEST_F(Hri, NeverSaysANameThatSheDidNotHear)
{
  m_canHear = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(m_introductions.size(), 2U);
  EXPECT_EQ(
    m_introductions[0],
    "first_guest|listener=our first guest;name=our second guest;drink=a secret");
}

TEST_F(Hri, SaysNothingOfTheClothesThatSheCouldNotDescribe)
{
  m_canDescribe = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(
    std::ranges::none_of(
      m_said, [](const auto & phrase) {return phrase.starts_with("guest.describe");}));
  EXPECT_EQ(m_introductions.size(), 2U);
}

TEST_F(Hri, WithoutADoorbellSheGoesToTheEntranceAnyway)
{
  m_hasDoorbell = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("guest.doorbell|"), 0);
  EXPECT_EQ(m_introductions.size(), 2U);
}

TEST_F(Hri, WithoutAFreeSeatInSightAnyWillDo)
{
  m_hasSeats = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("guest.any_seat|name=Emma"), 1);
  EXPECT_EQ(m_introductions.size(), 2U);
}

TEST_F(Hri, IntroducesNobodyIfTheSecondGuestDoesNotCome)
{
  BT::TestNodeConfig wait;
  wait.complete_func = [this] {
      return m_guests == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
  m_factory.addSubstitutionRule("*WaitForGuest*", wait);
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(times("person.not_found|"), 1);
  EXPECT_TRUE(m_introductions.empty());
}

TEST_F(Hri, CarriesTheBagBehindTheHost)
{
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(m_handovers, (std::vector<std::string>{"receive", "drop"}));
  EXPECT_EQ(times("bag.detected|"), 1);
  EXPECT_EQ(times("bag.ask_host|"), 1);
  EXPECT_EQ(times("follow.arrived|"), 1);
  EXPECT_EQ(m_said.back(), "bag.left|");
}

TEST_F(Hri, FollowsTheHostAlsoWithoutTheBag)
{
  m_hasBag = false;
  EXPECT_EQ(runMission(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(m_handovers.empty());
  EXPECT_EQ(times("bag.not_received|"), 1);
  EXPECT_EQ(times("follow.ask_host|"), 1);
  EXPECT_EQ(times("follow.arrived|"), 1);
}
