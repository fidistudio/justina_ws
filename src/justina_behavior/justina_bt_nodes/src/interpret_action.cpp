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

#include <cstdint>
#include <string>
#include <vector>

namespace justina_bt_nodes
{

namespace
{

using Interpret = justina_interfaces::action::Interpret;
using ParamPatch = justina_interfaces::msg::ParamPatch;
using PlannedTask = justina_interfaces::msg::PlannedTask;

}  // namespace

InterpretAction::InterpretAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Interpret>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList InterpretAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("mode", "plan", "plan, amend or answer"),
      BT::InputPort<std::string>("text", "What the person said"),
      BT::InputPort<std::string>(
        "task_schema", "{@task_schema}",
        "plan and amend: the enabled Tasks, as TaskCatalog writes them"),
      BT::InputPort<std::vector<PlannedTask>>("current_plan", "amend: what she is doing"),
      BT::OutputPort<std::vector<PlannedTask>>("plan", "The Tasks to do, in order"),
      BT::OutputPort<ParamPatch>("patch", "amend: the argument that changes"),
      BT::OutputPort<std::string>("answer", "answer: the sentences to say"),
      BT::OutputPort<std::string>("explanation", "What it could not do or does not know"),
      BT::OutputPort<std::uint8_t>(
        "code",
        "Interpret result code: 0 OK, 1 UNSUPPORTED, 2 UNKNOWN_ENTITY, 3 PARSE_ERROR, 5 FINISHED"),
  });
}

bool InterpretAction::setGoal(Goal & goal)
{
  const auto mode = getInput<std::string>("mode").value_or("");
  const auto text = getInput<std::string>("text");
  if (!text || (mode != "plan" && mode != "amend" && mode != "answer")) {
    RCLCPP_ERROR(logger(), "%s: it needs a text, and mode plan, amend or answer", name().c_str());
    return false;
  }
  goal.text = *text;
  if (mode == "answer") {
    goal.mode = Goal::ANSWER;
    return true;
  }
  const auto schema = getInput<std::string>("task_schema");
  if (!schema) {
    RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), schema.error().c_str());
    return false;
  }
  goal.task_schema_json = *schema;
  goal.mode = Goal::PLAN;
  if (mode == "amend") {
    const auto plan = getInput<std::vector<PlannedTask>>("current_plan");
    if (!plan) {
      RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), plan.error().c_str());
      return false;
    }
    goal.mode = Goal::AMEND;
    goal.current_plan = *plan;
  }
  return true;
}

BT::NodeStatus InterpretAction::onResultReceived(const WrappedResult & result)
{
  const auto & answer = *result.result;
  setOutput("plan", answer.plan);
  setOutput("patch", answer.patch);
  setOutput("answer", answer.answer);
  setOutput("explanation", answer.explanation);
  setOutput("code", answer.code);
  if (answer.code != Interpret::Result::OK) {
    RCLCPP_INFO(
      logger(), "%s: Interpret answered code %u (%s)", name().c_str(), answer.code,
      answer.explanation.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus InterpretAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
