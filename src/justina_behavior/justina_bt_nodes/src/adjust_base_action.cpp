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

#include "justina_bt_nodes/adjust_base_action.hpp"

#include <optional>
#include <string>

#include "justina_bt_nodes/navigate_to_action.hpp"  // reads a pose written in the XML

namespace justina_bt_nodes
{

AdjustBaseAction::AdjustBaseAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: DrainedActionNode<justina_interfaces::action::AdjustBase>(name, config, params)
{
}

BT::PortsList AdjustBaseAction::providedPorts()
{
  return providedBasicPorts(
    {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Pose to reach: x;y;yaw in map")});
}

bool AdjustBaseAction::setGoal(Goal & goal)
{
  const auto pose = getInput<geometry_msgs::msg::PoseStamped>("goal");
  if (!pose) {
    RCLCPP_ERROR(logger(), "%s: no goal: %s", name().c_str(), pose.error().c_str());
    return false;
  }
  goal.target = *pose;
  return true;
}

BT::NodeStatus AdjustBaseAction::onResultReceived(const WrappedResult & /*result*/)
{
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus AdjustBaseAction::onFailure(
  BT::ActionNodeErrorCode error, const std::optional<WrappedResult> & result)
{
  // Not a warning: a goal that is too far is usual, and NavigateTo takes it.
  RCLCPP_INFO(
    logger(), "%s: %s: %s", name().c_str(), BT::toStr(error),
    result && result->result ? result->result->error_msg.c_str() : "");
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
