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

#include "justina_bt_nodes/move_to_named_pose_action.hpp"

#include <algorithm>
#include <array>
#include <string>
#include <utility>

namespace justina_bt_nodes
{

namespace
{

using justina_interfaces::msg::Arm;
using justina_interfaces::msg::ManipulationOutcome;

constexpr std::array<std::pair<std::string_view, std::uint8_t>, 4> kArms{{
  {"any", Arm::ANY},
  {"left", Arm::LEFT},
  {"right", Arm::RIGHT},
  {"both", Arm::BOTH},
}};

}  // namespace

std::optional<std::uint8_t> armFromString(std::string_view text)
{
  const auto arm = std::ranges::find(kArms, text, [](const auto & entry) {return entry.first;});
  if (arm == kArms.end()) {
    return std::nullopt;
  }
  return arm->second;
}

MoveToNamedPoseAction::MoveToNamedPoseAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<justina_interfaces::action::MoveToNamedPose>(
    name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList MoveToNamedPoseAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("pose", "Name in justina_bringup/config/poses.yaml"),
      BT::InputPort<std::string>(
        "arm", "any", "left or right: only that arm; any or both: all that the pose has"),
      BT::OutputPort<std::uint8_t>("code", "Code of ManipulationOutcome, 0 SUCCEEDED"),
  });
}

bool MoveToNamedPoseAction::setGoal(Goal & goal)
{
  const auto pose = getInput<std::string>("pose");
  if (!pose) {
    RCLCPP_ERROR(logger(), "%s: no pose: %s", name().c_str(), pose.error().c_str());
    return false;
  }
  const auto armName = getInput<std::string>("arm").value_or("any");
  const auto arm = armFromString(armName);
  if (!arm) {
    RCLCPP_ERROR(logger(), "%s: unknown arm '%s'", name().c_str(), armName.c_str());
    return false;
  }
  goal.name = *pose;
  goal.arm.value = *arm;
  return true;
}

BT::NodeStatus MoveToNamedPoseAction::onResultReceived(const WrappedResult & result)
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

BT::NodeStatus MoveToNamedPoseAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
