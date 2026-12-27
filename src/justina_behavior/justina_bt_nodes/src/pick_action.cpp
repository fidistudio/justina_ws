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

#include "justina_bt_nodes/pick_action.hpp"

#include <cstdint>

#include "justina_bt_nodes/move_to_named_pose_action.hpp"

namespace justina_bt_nodes
{

using justina_interfaces::action::Pick;
using justina_interfaces::msg::Detection;
using justina_interfaces::msg::ManipulationOutcome;

Pick::Goal pickGoalOf(const Detection & detection)
{
  Pick::Goal goal;
  if (!detection.detection.results.empty()) {
    goal.object_id = detection.detection.results.front().hypothesis.class_id;
  }
  goal.object_pose.header = detection.detection.header;
  goal.object_pose.pose = detection.detection.bbox.center;
  goal.object_size = detection.detection.bbox.size;
  return goal;
}

PickAction::PickAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Pick>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList PickAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<Detection>("object", "What to pick, from DetectObjects"),
      BT::InputPort<std::string>("arm", "any", "any, left or right"),
      BT::InputPort<bool>("may_open_arm", false, "To the side; look there before"),
      BT::InputPort<bool>("leave_arm_out", false, "End with the object lifted; then go back"),
      BT::OutputPort<std::string>("arm_used", "left_arm or right_arm, as soon as it chooses"),
      BT::OutputPort<std::uint8_t>("code", "Code of ManipulationOutcome, 0 SUCCEEDED"),
  });
}

bool PickAction::setGoal(Goal & goal)
{
  const auto object = getInput<Detection>("object");
  if (!object) {
    RCLCPP_ERROR(logger(), "%s: no object: %s", name().c_str(), object.error().c_str());
    return false;
  }
  const auto armName = getInput<std::string>("arm").value_or("any");
  const auto arm = armFromString(armName);
  if (!arm) {
    RCLCPP_ERROR(logger(), "%s: unknown arm '%s'", name().c_str(), armName.c_str());
    return false;
  }
  goal = pickGoalOf(*object);
  goal.arm.value = *arm;
  goal.may_open_arm = getInput<bool>("may_open_arm").value_or(false);
  goal.leave_arm_out = getInput<bool>("leave_arm_out").value_or(false);
  return true;
}

BT::NodeStatus PickAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
{
  setOutput("arm_used", feedback->arm_used);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PickAction::onResultReceived(const WrappedResult & result)
{
  const auto & outcome = result.result->outcome;
  setOutput("code", outcome.code);
  setOutput("arm_used", outcome.arm_used);
  if (outcome.code != ManipulationOutcome::SUCCEEDED) {
    RCLCPP_WARN(
      logger(), "%s: Manipulation answered code %u: %s", name().c_str(), outcome.code,
      outcome.message.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus PickAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
