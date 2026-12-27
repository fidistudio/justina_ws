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

#include "justina_bt_nodes/back_up_action.hpp"

#include <optional>
#include <string>

#include "rclcpp/duration.hpp"

namespace justina_bt_nodes
{

namespace
{

constexpr double kSpeed{0.1};        // m/s, the most that velocity_smoother lets through
constexpr double kTimeToSpare{5.0};  // s

}  // namespace

BackUpAction::BackUpAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: DrainedActionNode<nav2_msgs::action::BackUp>(name, config, params)
{
}

BT::PortsList BackUpAction::providedPorts()
{
  return providedBasicPorts({BT::InputPort<double>("distance", "Metres to go back")});
}

bool BackUpAction::setGoal(Goal & goal)
{
  const auto distance = getInput<double>("distance");
  if (!distance) {
    RCLCPP_ERROR(logger(), "%s: no distance: %s", name().c_str(), distance.error().c_str());
    return false;
  }
  goal.target.x = *distance;
  goal.speed = static_cast<float>(kSpeed);
  goal.time_allowance = rclcpp::Duration::from_seconds(*distance / kSpeed + kTimeToSpare);
  return true;
}

BT::NodeStatus BackUpAction::onResultReceived(const WrappedResult & /*result*/)
{
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus BackUpAction::onFailure(
  BT::ActionNodeErrorCode error, const std::optional<WrappedResult> & result)
{
  RCLCPP_WARN(
    logger(), "%s: %s: %s", name().c_str(), BT::toStr(error),
    result && result->result ? result->result->error_msg.c_str() : "");
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
