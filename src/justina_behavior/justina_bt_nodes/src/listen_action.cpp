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


#include "justina_bt_nodes/listen_action.hpp"

#include <string>

namespace justina_bt_nodes
{

namespace
{

using Listen = justina_interfaces::action::Listen;

}  // namespace

std::optional<std::uint8_t> listenModeFromString(std::string_view text)
{
  if (text == "free_text") {
    return Listen::Goal::FREE_TEXT;
  }
  if (text == "closed_set") {
    return Listen::Goal::CLOSED_SET;
  }
  if (text == "yes_no") {
    return Listen::Goal::YES_NO;
  }
  return std::nullopt;
}

ListenAction::ListenAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Listen>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList ListenAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("mode", "free_text", "free_text, closed_set or yes_no"),
      BT::InputPort<std::string>(
        "vocabulary", "",
        "Knowledge kind: the answers of closed_set, or the kinds that hint at free_text"),
      BT::InputPort<float>("timeout_s", 8.0F, "Give up if nobody starts speaking by then"),
      BT::InputPort<std::uint16_t>("min_silence_ms", 0, "End of phrase; 0 = Listen's parameter"),
      BT::InputPort<float>("max_utterance_s", 0.0F, "Longest phrase; 0 = Listen's parameter"),
      BT::OutputPort<std::string>("text", "What was heard"),
      BT::OutputPort<std::string>("entity_id", "Knowledge id (closed_set) or yes/no"),
      BT::OutputPort<float>("confidence", "From 0 to 1"),
      BT::OutputPort<std::uint8_t>("code", "Listen result code: 0 OK, 1 TIMEOUT, 2 NO_MATCH"),
  });
}

bool ListenAction::setGoal(Goal & goal)
{
  const auto mode = listenModeFromString(getInput<std::string>("mode").value_or("free_text"));
  if (!mode) {
    RCLCPP_ERROR(
      logger(), "%s: mode must be free_text, closed_set or yes_no", name().c_str());
    return false;
  }
  goal.mode = *mode;
  goal.vocabulary_kind = getInput<std::string>("vocabulary").value_or("");
  if (goal.mode == Goal::CLOSED_SET && goal.vocabulary_kind.empty()) {
    RCLCPP_ERROR(logger(), "%s: closed_set needs a vocabulary", name().c_str());
    return false;
  }
  goal.timeout_s = getInput<float>("timeout_s").value_or(8.0F);
  goal.min_silence_ms = getInput<std::uint16_t>("min_silence_ms").value_or(0);
  goal.max_utterance_s = getInput<float>("max_utterance_s").value_or(0.0F);
  return true;
}

BT::NodeStatus ListenAction::onResultReceived(const WrappedResult & result)
{
  const auto & answer = *result.result;
  setOutput("text", answer.text);
  setOutput("entity_id", answer.entity_id);
  setOutput("confidence", answer.confidence);
  setOutput("code", answer.code);
  if (answer.code != Listen::Result::OK) {
    RCLCPP_INFO(
      logger(), "%s: Listen answered code %u (heard '%s')", name().c_str(), answer.code,
      answer.text.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ListenAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
