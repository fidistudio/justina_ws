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

#include "justina_bt_nodes/handover_action.hpp"

#include <cstdint>
#include <memory>
#include <string>

#include "justina_bt_nodes/move_to_named_pose_action.hpp"

namespace justina_bt_nodes
{

using justina_interfaces::action::Handover;
using justina_interfaces::msg::ManipulationOutcome;

HandoverAction::HandoverAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Handover>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList HandoverAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>(
        "direction", "receive a bag from a person, or drop it on the floor"),
      BT::InputPort<std::string>("arm", "any", "left or right; any is the left one"),
      BT::OutputPort<std::string>("step", "approach, ready, detected, close; lower, release"),
      BT::OutputPort<std::uint8_t>("code", "Code of ManipulationOutcome, 0 SUCCEEDED"),
  });
}

bool HandoverAction::setGoal(Goal & goal)
{
  const auto direction = getInput<std::string>("direction").value_or("");
  if (direction != "receive" && direction != "drop") {
    RCLCPP_ERROR(logger(), "%s: unknown direction '%s'", name().c_str(), direction.c_str());
    return false;
  }
  const auto armName = getInput<std::string>("arm").value_or("any");
  const auto arm = armFromString(armName);
  if (!arm) {
    RCLCPP_ERROR(logger(), "%s: unknown arm '%s'", name().c_str(), armName.c_str());
    return false;
  }
  goal.direction = direction == "drop" ? Goal::DROP : Goal::RECEIVE;
  goal.arm.value = *arm;
  return true;
}

BT::NodeStatus HandoverAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
{
  setOutput("step", feedback->step);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus HandoverAction::onResultReceived(const WrappedResult & result)
{
  const auto & outcome = result.result->outcome;
  setOutput("code", outcome.code);
  if (outcome.code != ManipulationOutcome::SUCCEEDED) {
    RCLCPP_WARN(
      logger(), "%s: Manipulation answered code %u: %s", name().c_str(), outcome.code,
      outcome.message.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus HandoverAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
