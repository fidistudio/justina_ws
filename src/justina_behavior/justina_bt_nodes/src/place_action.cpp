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

#include "justina_bt_nodes/place_action.hpp"

#include <cstdint>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_bt_nodes/move_to_named_pose_action.hpp"

namespace justina_bt_nodes
{

using justina_interfaces::action::Place;
using justina_interfaces::msg::ManipulationOutcome;

namespace
{

using Placements = std::vector<geometry_msgs::msg::PoseStamped>;

}  // namespace

PlaceAction::PlaceAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Place>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList PlaceAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<Placements>("placements", "Where, from PerceivePlacement, best first"),
      BT::InputPort<std::string>("arm", "any", "any (the one that holds something), left or right"),
      BT::OutputPort<std::string>("arm_used", "left_arm or right_arm"),
      BT::OutputPort<std::uint8_t>("code", "Code of ManipulationOutcome, 0 SUCCEEDED"),
  });
}

bool PlaceAction::setGoal(Goal & goal)
{
  const auto placements = getInput<Placements>("placements");
  if (!placements) {
    RCLCPP_ERROR(logger(), "%s: no placements: %s", name().c_str(), placements.error().c_str());
    return false;
  }
  const auto armName = getInput<std::string>("arm").value_or("any");
  const auto arm = armFromString(armName);
  if (!arm) {
    RCLCPP_ERROR(logger(), "%s: unknown arm '%s'", name().c_str(), armName.c_str());
    return false;
  }
  goal.placements = *placements;
  goal.arm.value = *arm;
  return true;
}

BT::NodeStatus PlaceAction::onResultReceived(const WrappedResult & result)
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

BT::NodeStatus PlaceAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
