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


#include "justina_bt_nodes/say_action.hpp"

#include <algorithm>
#include <string>
#include <utility>

namespace justina_bt_nodes
{

namespace
{

using Say = justina_interfaces::action::Say;

const rclcpp::Logger kLogger = rclcpp::get_logger("justina_bt_nodes.Say");

}  // namespace

std::optional<std::vector<diagnostic_msgs::msg::KeyValue>> parseSlots(std::string_view text)
{
  std::vector<diagnostic_msgs::msg::KeyValue> slots;
  if (text.empty()) {
    return slots;
  }
  for (const auto pair : BT::splitString(text, ';')) {
    const auto separator = pair.find('=');
    if (separator == std::string_view::npos || separator == 0) {
      return std::nullopt;
    }
    diagnostic_msgs::msg::KeyValue slot;
    slot.key = std::string{pair.substr(0, separator)};
    slot.value = std::string{pair.substr(separator + 1)};
    std::ranges::replace(slot.value, '_', ' ');  // ids are said as words
    slots.push_back(std::move(slot));
  }
  return slots;
}

std::optional<Say::Goal> readSayGoal(const BT::TreeNode & node)
{
  const auto slots = parseSlots(node.getInput<std::string>("slots").value_or(""));
  if (!slots) {
    RCLCPP_ERROR(
      kLogger, "%s: slots must look like key=value;key=value", node.name().c_str());
    return std::nullopt;
  }
  Say::Goal goal;
  goal.template_key = node.getInput<std::string>("template_key").value_or("");
  goal.text = node.getInput<std::string>("text").value_or("");
  goal.slots = *slots;
  goal.interrupt = node.getInput<bool>("interrupt").value_or(false);
  return goal;
}

SayAction::SayAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Say>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList SayAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("template_key", "", "PhraseBank key, e.g. plan.goto"),
      BT::InputPort<std::string>("slots", "", "Template slots: key=value;key=value"),
      BT::InputPort<std::string>("text", "", "Free text, said when template_key is empty"),
      BT::InputPort<bool>("interrupt", false, "Cut the current sentence and speak at once"),
      BT::OutputPort<std::string>("spoken", "The sentence that was said"),
  });
}

bool SayAction::setGoal(Goal & goal)
{
  auto read = readSayGoal(*this);
  if (!read) {
    return false;
  }
  goal = *std::move(read);
  return true;
}

BT::NodeStatus SayAction::onResultReceived(const WrappedResult & result)
{
  if (result.result->code != Say::Result::OK) {
    RCLCPP_WARN(
      logger(), "%s: Say answered code %u and said '%s'", name().c_str(), result.result->code,
      result.result->spoken.c_str());
  }
  setOutput("spoken", result.result->spoken);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SayAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
