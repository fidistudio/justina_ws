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
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/drained_action_node.hpp"
#include "justina_interfaces/action/move_to_named_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace
{

using justina_interfaces::action::MoveToNamedPose;
using namespace std::chrono_literals;

class MoveNode : public justina_bt_nodes::DrainedActionNode<MoveToNamedPose>
{
public:
  using DrainedActionNode::DrainedActionNode;

  static BT::PortsList providedPorts()
  {
    return {};
  }

  bool setGoal(Goal &) override
  {
    return true;
  }

  BT::NodeStatus onResultReceived(const WrappedResult &) override
  {
    return BT::NodeStatus::SUCCESS;
  }

  void onHalt() override
  {
    ++s_halts;
  }

  static inline int s_halts{0};
};

}  // namespace

TEST(DrainedActionNode, HaltsAGoalWhoseResultAnotherNodeTook)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveToNamedPose>;
  rclcpp::init(0, nullptr);
  const auto node = std::make_shared<rclcpp::Node>("executive");
  const auto robot = std::make_shared<rclcpp::Node>("robot");
  std::shared_ptr<GoalHandle> goal;
  const auto server = rclcpp_action::create_server<MoveToNamedPose>(
    robot, "move",
    [](const auto &, const auto &) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
    [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&goal](const std::shared_ptr<GoalHandle> & accepted) {goal = accepted;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(robot);

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<MoveNode>("Move", BT::RosNodeParams{node, "move"});
  const std::string xml{
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><Move/></BehaviorTree></root>"};
  auto first = factory.createTreeFromText(xml);
  auto second = factory.createTreeFromText(xml);  // with the same client

  const auto client = rclcpp_action::create_client<MoveToNamedPose>(node, "move");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  for (int i = 0; i < 20; ++i) {  // until the client has the handle and asks for the result
    ASSERT_EQ(first.tickOnce(), BT::NodeStatus::RUNNING);
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(goal);
  goal->succeed(std::make_shared<MoveToNamedPose::Result>());
  for (int i = 0; i < 20; ++i) {
    executor.spin_some();
    second.tickOnce();  // takes the result of the first
    std::this_thread::sleep_for(10ms);
  }

  EXPECT_NO_THROW(first.rootNode()->haltNode());
  EXPECT_EQ(MoveNode::s_halts, 1);

  std::jthread spinner{[&executor] {executor.spin();}};  // answers the last cancel
  goal->abort(std::make_shared<MoveToNamedPose::Result>());
  second.haltTree();
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
}
