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


#include "justina_bt_nodes/release_skill.hpp"

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

namespace
{

const rclcpp::Logger kLogger = rclcpp::get_logger("justina_bt_nodes.ReleaseSkill");

}  // namespace

ReleaseSkill::ReleaseSkill(
  const std::string & name, const BT::NodeConfig & config, SkillRegistry & registry)
: BT::StatefulActionNode(name, config),
  m_registry{registry}
{
}

BT::PortsList ReleaseSkill::providedPorts()
{
  return {
    BT::InputPort<std::string>("skill", "Skill name, as in the executive's skills parameter"),
  };
}

BT::NodeStatus ReleaseSkill::onStart()
{
  const auto skill = getInput<std::string>("skill");
  if (!skill || !m_registry.contains(*skill)) {
    RCLCPP_ERROR(kLogger, "%s: unknown skill '%s'", name().c_str(), skill.value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  m_skill = *skill;
  return release();
}

BT::NodeStatus ReleaseSkill::onRunning()
{
  return release();
}

void ReleaseSkill::onHalted()
{
}

BT::NodeStatus ReleaseSkill::release()
{
  switch (m_registry.release(m_skill)) {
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
