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
#include <memory>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_interfaces/action/detect_objects.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;
using justina_interfaces::action::DetectObjects;

namespace
{

/// A DetectObjects Skill that sees what the test says, the best one first.
class DetectObjectsTest : public ::testing::Test
{
protected:
  using GoalHandle = rclcpp_action::ServerGoalHandle<DetectObjects>;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  DetectObjectsTest()
  {
    m_executor.add_node(m_skill->get_node_base_interface());
    m_executor.add_node(m_executive);
    justina_bt_nodes::registerNodes(m_factory, m_executive, m_registry);
  }

  void see(double x, double y, double z)
  {
    auto & detection = m_result->detections.emplace_back().detection;
    detection.header.frame_id = "map";
    detection.bbox.center.position.x = x;
    detection.bbox.center.position.y = y;
    detection.bbox.center.position.z = z;
    detection.results.emplace_back().hypothesis.class_id = "coke";
  }

  /// Looks for the coke once, for 5 s at most.
  BT::NodeStatus look(const std::string & ports)
  {
    m_tree = m_factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><DetectObjects queries="coke" )" +
      ports + R"( position="{position}" code="{code}"/></BehaviorTree></root>)");
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    auto status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
      status = m_tree.tickOnce();
      m_executor.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    return status;
  }

  template<class T>
  T read(const std::string & entry) {return m_tree.rootBlackboard()->get<T>(entry);}

private:
  std::shared_ptr<DetectObjects::Result> m_result{std::make_shared<DetectObjects::Result>()};
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> m_skill{
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("detect_objects", "perception")};
  rclcpp::Node::SharedPtr m_executive{std::make_shared<rclcpp::Node>("executive")};
  rclcpp_action::Server<DetectObjects>::SharedPtr m_server{
    rclcpp_action::create_server<DetectObjects>(
      m_skill, "detect_objects",
      [](const auto &, const auto &) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> & goal) {goal->succeed(m_result);})};
  justina_bt_nodes::SkillRegistry m_registry{
    *m_executive, {{"detect_objects", {.lifecycleNode = "/perception/detect_objects"}}}, 0, 5s};
  rclcpp::executors::SingleThreadedExecutor m_executor;
  BT::BehaviorTreeFactory m_factory;
  BT::Tree m_tree;
};

constexpr char kDiningTable[]{R"(surface="2.05;0.5;0.75")"};

}  // namespace

TEST_F(DetectObjectsTest, TakesTheOneOnTheFurnitureWhereItLooks)
{
  see(2.80, -1.66, 1.14);  // in the pantry, and the detector likes it more
  see(2.45, 0.50, 0.81);

  ASSERT_EQ(look(kDiningTable), BT::NodeStatus::SUCCESS);

  const auto coke = read<geometry_msgs::msg::PointStamped>("position").point;
  EXPECT_DOUBLE_EQ(coke.x, 2.45);
  EXPECT_DOUBLE_EQ(coke.y, 0.50);
}

TEST_F(DetectObjectsTest, DoesNotFindWhatIsOnlyOnOtherFurniture)
{
  see(2.80, -1.66, 1.14);

  EXPECT_EQ(look(kDiningTable), BT::NodeStatus::FAILURE);
  EXPECT_EQ(read<std::uint8_t>("code"), DetectObjects::Result::NOT_FOUND);
}

TEST_F(DetectObjectsTest, WithoutASurfaceTakesTheBestInSight)
{
  see(2.80, -1.66, 1.14);
  see(2.45, 0.50, 0.81);

  ASSERT_EQ(look(""), BT::NodeStatus::SUCCESS);

  EXPECT_DOUBLE_EQ(read<geometry_msgs::msg::PointStamped>("position").point.x, 2.80);
}
