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

#ifndef JUSTINA_BT_NODES__INTERPRET_ACTION_HPP_
#define JUSTINA_BT_NODES__INTERPRET_ACTION_HPP_

#include <string>
#include <string_view>
#include <vector>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/interpret.hpp"
#include "justina_interfaces/msg/planned_task.hpp"

namespace justina_bt_nodes
{

/// The plan in one line, to log it or to say it:
/// "BringObject, object coke, destination white table, then GoTo, location desk".
[[nodiscard]] std::string describePlan(
  const std::vector<justina_interfaces::msg::PlannedTask> & plan);

/// Turns what a person said into a plan with the Interpret Skill
/// (/reasoning/interpret, mode PLAN).
///
///   <Interpret text="{command}" plan="{plan}" summary="{summary}"/>
///
/// task_schema defaults to {@task_schema}, which the executive fills with the
/// enabled Tasks of its catalog. SUCCESS only when Interpret answers OK;
/// otherwise FAILURE, with the code on the code port and, for UNSUPPORTED and
/// UNKNOWN_ENTITY, what it could not do or does not know on explanation.
class InterpretAction : public SkillActionNode<justina_interfaces::action::Interpret>
{
public:
  static constexpr std::string_view kSkill{"interpret"};

  InterpretAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__INTERPRET_ACTION_HPP_
