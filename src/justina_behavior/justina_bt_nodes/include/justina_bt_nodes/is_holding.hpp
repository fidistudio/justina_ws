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

#ifndef JUSTINA_BT_NODES__IS_HOLDING_HPP_
#define JUSTINA_BT_NODES__IS_HOLDING_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "justina_interfaces/msg/manipulation_status.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

/// Tells whether a gripper holds an object (/manipulation/status).
///
///   <IsHolding object="coke" arm_used="{arm}"/>
///
/// object is an id of the knowledge base, not a category; without it, any object will do.
/// FAILURE if no gripper holds it, or if Manipulation says nothing in a second.
class IsHolding : public BT::StatefulActionNode
{
public:
  IsHolding(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  using Status = justina_interfaces::msg::ManipulationStatus;

  std::optional<Status> m_status;
  rclcpp::Subscription<Status>::SharedPtr m_subscription;
  std::chrono::steady_clock::time_point m_deadline;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__IS_HOLDING_HPP_
