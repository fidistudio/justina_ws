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


#ifndef JUSTINA_BT_NODES__NAVIGATE_TO_ACTION_HPP_
#define JUSTINA_BT_NODES__NAVIGATE_TO_ACTION_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_bt_nodes/drained_action_node.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

namespace BT
{

/// Lets a port of type PoseStamped be written in the XML as "x;y;yaw", in
/// metres and radians in the map frame.
template<>
geometry_msgs::msg::PoseStamped convertFromString(StringView text);

}  // namespace BT

namespace justina_bt_nodes
{

/// Drives the base to a pose with Nav2 (nav2_msgs/NavigateToPose).
///
///   <NavigateTo goal="2.0;-1.2;0.0"/>
///   <NavigateTo goal="{pose}" distance="{distance}"/>
///
/// Navigation is not prepared on demand: Nav2's own lifecycle manager starts
/// it with the robot, so this is a plain DrainedActionNode.
class NavigateToAction : public DrainedActionNode<nav2_msgs::action::NavigateToPose>
{
public:
  NavigateToAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(
    BT::ActionNodeErrorCode error, const std::optional<WrappedResult> & result) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__NAVIGATE_TO_ACTION_HPP_
