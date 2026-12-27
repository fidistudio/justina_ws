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

#include "justina_bt_nodes/interpret_action.hpp"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace justina_bt_nodes
{

namespace
{

using Interpret = justina_interfaces::action::Interpret;
using PlannedTask = justina_interfaces::msg::PlannedTask;

}  // namespace

std::string describePlan(const std::vector<PlannedTask> & plan)
{
  std::string text;
  for (const auto & step : plan) {
    if (!text.empty()) {
      text += ", then ";
    }
    text += step.task;
    for (const auto & arg : step.args) {
      text += ", " + arg.key + " " + arg.value;
    }
  }
  std::ranges::replace(text, '_', ' ');
  return text;
}

InterpretAction::InterpretAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Interpret>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList InterpretAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("text", "What the person said"),
      BT::InputPort<std::string>(
        "task_schema", "{@task_schema}", "The enabled Tasks, as TaskCatalog writes them"),
      BT::OutputPort<std::vector<PlannedTask>>("plan", "The Tasks to do, in order"),
      BT::OutputPort<std::string>("summary", "The plan in one line, for Say"),
      BT::OutputPort<std::string>("explanation", "What it could not do or does not know"),
      BT::OutputPort<std::uint8_t>(
        "code", "Interpret result code: 0 OK, 1 UNSUPPORTED, 2 UNKNOWN_ENTITY, 3 PARSE_ERROR"),
  });
}

bool InterpretAction::setGoal(Goal & goal)
{
  const auto text = getInput<std::string>("text");
  const auto schema = getInput<std::string>("task_schema");
  if (!text || !schema) {
    RCLCPP_ERROR(
      logger(), "%s: %s", name().c_str(), (!text ? text.error() : schema.error()).c_str());
    return false;
  }
  goal.mode = Goal::PLAN;
  goal.text = *text;
  goal.task_schema_json = *schema;
  return true;
}

BT::NodeStatus InterpretAction::onResultReceived(const WrappedResult & result)
{
  const auto & answer = *result.result;
  const auto summary = describePlan(answer.plan);
  setOutput("plan", answer.plan);
  setOutput("summary", summary);
  setOutput("explanation", answer.explanation);
  setOutput("code", answer.code);
  if (answer.code != Interpret::Result::OK) {
    RCLCPP_INFO(
      logger(), "%s: Interpret answered code %u (%s)", name().c_str(), answer.code,
      answer.explanation.c_str());
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(logger(), "%s: %s", name().c_str(), summary.c_str());
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus InterpretAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
