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

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/wait_for_call.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(WaitForCall, EndsOnlyWhenSomebodyCalls)
{
  using justina_interfaces::msg::Attention;
  rclcpp::init(0, nullptr);
  const auto node = std::make_shared<rclcpp::Node>("executive");
  const auto caller = node->create_publisher<Attention>("attention", rclcpp::QoS{1});
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<justina_bt_nodes::WaitForCall>(
    "WaitForCall", BT::RosNodeParams{node, "attention"});
  auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><WaitForCall/></BehaviorTree></root>");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  // Ticks at 100 Hz until it ends or half a second passes.
  const auto run = [&](bool isCalling) {
      auto status = tree.tickOnce();
      for (int i = 0; i < 50 && status == BT::NodeStatus::RUNNING; ++i) {
        if (isCalling) {
          caller->publish(Attention{});
        }
        rclcpp::sleep_for(std::chrono::milliseconds{10});
        executor.spin_some();
        status = tree.tickOnce();
      }
      return status;
    };

  EXPECT_EQ(run(false), BT::NodeStatus::RUNNING);
  EXPECT_EQ(run(true), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(run(false), BT::NodeStatus::RUNNING);  // it forgets the last call
  rclcpp::shutdown();
}
