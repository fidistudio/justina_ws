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


#ifndef JUSTINA_BT_NODES__SKILL_ACTION_NODE_HPP_
#define JUSTINA_BT_NODES__SKILL_ACTION_NODE_HPP_

#include <string>
#include <utility>

#include "justina_bt_nodes/drained_action_node.hpp"
#include "justina_bt_nodes/skill_registry.hpp"

namespace justina_bt_nodes
{

/// Base of every BT node that sends a Goal to a Skill with a lifecycle.
///
/// Before the first Goal it asks the SkillRegistry for the Skill in Active
/// and returns RUNNING while it gets there, so a Task works even if nobody
/// prepared the Skill. Subclasses only build the Goal (setGoal) and read the
/// result (onResultReceived), as with any BT::RosActionNode.
///
/// The action client is created once the Skill is Active, not when the tree
/// is built: a Skill serves its action only after configure, and
/// RosActionNode would otherwise wait for it, and log an error, per node.
template<class ActionT>
class SkillActionNode : public DrainedActionNode<ActionT>
{
public:
  SkillActionNode(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry, std::string skill)
  : DrainedActionNode<ActionT>(name, config, withoutDefaultAction(params)),
    m_registry{registry},
    m_skill{std::move(skill)},
    m_defaultAction{params.default_port_value}
  {
    if (!m_registry.contains(m_skill)) {
      throw BT::RuntimeError(name, ": the skill '", m_skill, "' is not in the registry");
    }
  }

  BT::NodeStatus tick() override
  {
    if (this->status() == BT::NodeStatus::IDLE || m_isWaitingForSkill) {
      switch (m_registry.request(m_skill, SkillState::Active)) {
        case RequestStatus::Pending:
          m_isWaitingForSkill = true;
          return BT::NodeStatus::RUNNING;
        case RequestStatus::Failed:
          m_isWaitingForSkill = false;
          return BT::NodeStatus::FAILURE;
        case RequestStatus::Done:
          if (m_isWaitingForSkill) {
            // RosActionNode sends the Goal only when it starts from IDLE.
            m_isWaitingForSkill = false;
            this->resetStatus();
          }
          break;
      }
      if (!this->client_instance_) {  // no action_name port: the default one
        this->setActionName(m_defaultAction);
      }
    }
    return DrainedActionNode<ActionT>::tick();
  }

  void halt() override
  {
    if (m_isWaitingForSkill) {
      m_isWaitingForSkill = false;  // no Goal to cancel; the Skill keeps loading
      return;
    }
    BT::RosActionNode<ActionT>::halt();
  }

private:
  [[nodiscard]] static BT::RosNodeParams withoutDefaultAction(BT::RosNodeParams params)
  {
    params.default_port_value.clear();
    return params;
  }

  SkillRegistry & m_registry;
  std::string m_skill;
  std::string m_defaultAction;
  bool m_isWaitingForSkill{false};
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__SKILL_ACTION_NODE_HPP_
