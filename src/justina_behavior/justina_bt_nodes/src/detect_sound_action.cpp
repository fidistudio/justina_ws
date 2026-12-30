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

#include "justina_bt_nodes/detect_sound_action.hpp"

#include <string>

namespace justina_bt_nodes
{

DetectSoundAction::DetectSoundAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<justina_interfaces::action::DetectSound>(
    name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList DetectSoundAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("sound_class", "doorbell", "doorbell or knock"),
      BT::InputPort<float>("timeout_s", 0.0F, "How long to wait; 0 = DetectSound's parameter"),
  });
}

bool DetectSoundAction::setGoal(Goal & goal)
{
  goal.sound_class = getInput<std::string>("sound_class").value_or("doorbell");
  goal.timeout_s = getInput<float>("timeout_s").value_or(0.0F);
  return true;
}

BT::NodeStatus DetectSoundAction::onResultReceived(const WrappedResult & result)
{
  if (result.result->code != justina_interfaces::action::DetectSound::Result::DETECTED) {
    RCLCPP_INFO(logger(), "%s: it did not sound in time", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus DetectSoundAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
