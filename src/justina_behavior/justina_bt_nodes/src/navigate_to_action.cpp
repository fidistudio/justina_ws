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


#include "justina_bt_nodes/navigate_to_action.hpp"

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

namespace BT
{

template<>
geometry_msgs::msg::PoseStamped convertFromString(StringView text)
{
  const auto parts = splitString(text, ';');
  if (parts.size() != 3) {
    throw RuntimeError("a pose is written x;y;yaw, not '", text, "'");
  }
  const double yaw = convertFromString<double>(parts[2]);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = convertFromString<double>(parts[0]);
  pose.pose.position.y = convertFromString<double>(parts[1]);
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

}  // namespace BT

namespace justina_bt_nodes
{

NavigateToAction::NavigateToAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: DrainedActionNode<nav2_msgs::action::NavigateToPose>(name, config, params)
{
}

BT::PortsList NavigateToAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Pose to reach: x;y;yaw in map"),
      BT::OutputPort<double>("distance", "Metres left on the route, once there is one"),
      BT::OutputPort<std::uint16_t>("error_code", "Nav2 error code when it fails, 0 otherwise"),
  });
}

bool NavigateToAction::setGoal(Goal & goal)
{
  const auto pose = getInput<geometry_msgs::msg::PoseStamped>("goal");
  if (!pose) {
    RCLCPP_ERROR(logger(), "%s: no goal: %s", name().c_str(), pose.error().c_str());
    return false;
  }
  goal.pose = *pose;  // stamp 0: Nav2 uses the latest transform
  return true;
}

BT::NodeStatus NavigateToAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
{
  // Nav2 says 0 until it has a route.
  if (feedback->distance_remaining > 0.0F) {
    setOutput("distance", static_cast<double>(feedback->distance_remaining));
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateToAction::onResultReceived(const WrappedResult & result)
{
  setOutput("distance", 0.0);
  setOutput("error_code", result.result->error_code);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus NavigateToAction::onFailure(
  BT::ActionNodeErrorCode error, const std::optional<WrappedResult> & result)
{
  if (result && result->result) {
    setOutput("error_code", result->result->error_code);
    RCLCPP_ERROR(
      logger(), "%s: %s, Nav2 error %u: %s", name().c_str(), BT::toStr(error),
      result->result->error_code, result->result->error_msg.c_str());
  } else {
    RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
