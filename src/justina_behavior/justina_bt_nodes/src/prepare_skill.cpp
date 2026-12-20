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


#include "justina_bt_nodes/prepare_skill.hpp"

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

namespace
{

const rclcpp::Logger kLogger = rclcpp::get_logger("justina_bt_nodes.PrepareSkill");

}  // namespace

PrepareSkill::PrepareSkill(
  const std::string & name, const BT::NodeConfig & config, SkillRegistry & registry)
: BT::StatefulActionNode(name, config),
  m_registry{registry}
{
}

BT::PortsList PrepareSkill::providedPorts()
{
  return {
    BT::InputPort<std::string>("skill", "Skill name, as in the executive's skills parameter"),
    BT::InputPort<std::string>("state", "active", "inactive (loaded) or active"),
  };
}

BT::NodeStatus PrepareSkill::onStart()
{
  const auto skill = getInput<std::string>("skill");
  const auto state = getInput<std::string>("state");
  if (!skill || !m_registry.contains(*skill)) {
    RCLCPP_ERROR(kLogger, "%s: unknown skill '%s'", name().c_str(), skill.value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  const auto target = targetStateFromString(state.value_or(""));
  if (!target) {
    RCLCPP_ERROR(
      kLogger, "%s: state must be inactive or active, not '%s'", name().c_str(),
      state.value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  m_skill = *skill;
  m_target = *target;
  return request();
}

BT::NodeStatus PrepareSkill::onRunning()
{
  return request();
}

void PrepareSkill::onHalted()
{
}

BT::NodeStatus PrepareSkill::request()
{
  switch (m_registry.request(m_skill, m_target)) {
    case RequestStatus::Done:
      return BT::NodeStatus::SUCCESS;
    case RequestStatus::Failed:
      return BT::NodeStatus::FAILURE;
    case RequestStatus::Pending:
      break;
  }
  return BT::NodeStatus::RUNNING;
}

}  // namespace justina_bt_nodes
