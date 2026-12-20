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


#include "justina_bt_nodes/register_nodes.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "behaviortree_ros2/ros_node_params.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"
#include "justina_bt_nodes/prepare_skill.hpp"
#include "justina_bt_nodes/say_action.hpp"

namespace justina_bt_nodes
{

namespace
{

/// Time a server has to accept a Goal. BehaviorTree.ROS2 waits 1 s by
/// default, which a loaded Gazebo simulation can exceed.
constexpr std::chrono::milliseconds kServerTimeout{5000};

[[nodiscard]] BT::RosNodeParams actionParams(
  const std::shared_ptr<rclcpp::Node> & node, const std::string & action)
{
  BT::RosNodeParams params{node, action};
  params.server_timeout = kServerTimeout;
  return params;
}

}  // namespace

void registerNodes(
  BT::BehaviorTreeFactory & factory, const std::shared_ptr<rclcpp::Node> & node,
  SkillRegistry & registry)
{
  // The factory copies its extra arguments into every node it builds, so the
  // registry goes through std::ref. RosNodeParams names the default action;
  // a tree can change it with the action_name port.
  factory.registerNodeType<PrepareSkill>("PrepareSkill", std::ref(registry));
  factory.registerNodeType<SayAction>(
    "Say", actionParams(node, "/hri/say"), std::ref(registry));
  factory.registerNodeType<NavigateToAction>(
    "NavigateTo", actionParams(node, "/navigate_to_pose"));
}

}  // namespace justina_bt_nodes
