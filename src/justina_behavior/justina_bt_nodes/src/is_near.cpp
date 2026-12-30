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

#include "justina_bt_nodes/is_near.hpp"

#include <cmath>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
// It reads the ports when they are written in the XML.
#include "justina_bt_nodes/navigate_to_action.hpp"

namespace justina_bt_nodes
{

IsNear::IsNear(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode{name, config}
{
}

BT::PortsList IsNear::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("pose", "From GetRobotPose"),
    BT::InputPort<geometry_msgs::msg::PoseStamped>("place", "From ResolveLocation"),
    BT::InputPort<double>("distance", "Less than these metres is near"),
  };
}

BT::NodeStatus IsNear::tick()
{
  const auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
  const auto place = getInput<geometry_msgs::msg::PoseStamped>("place");
  const auto distance = getInput<double>("distance");
  if (!pose || !place || !distance) {
    throw BT::RuntimeError{"IsNear needs pose, place and distance"};
  }
  const auto & a = pose->pose.position;
  const auto & b = place->pose.position;
  return std::hypot(a.x - b.x, a.y - b.y) < *distance ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
