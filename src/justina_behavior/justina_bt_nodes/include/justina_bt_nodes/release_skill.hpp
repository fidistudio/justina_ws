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

#ifndef JUSTINA_BT_NODES__RELEASE_SKILL_HPP_
#define JUSTINA_BT_NODES__RELEASE_SKILL_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "justina_bt_nodes/skill_registry.hpp"

namespace justina_bt_nodes
{

/// Tells the registry that no remaining Task needs a Skill: it goes back to
/// the state its keep asks for in the current profile (hot stays Active, warm
/// goes to Inactive, cold to Unconfigured and frees its model).
///
///   <ReleaseSkill skill="listen"/>
///
/// Never blocks the tick. SUCCESS when the Skill gets there, FAILURE if a
/// transition fails or takes longer than the registry's timeout.
class ReleaseSkill : public BT::StatefulActionNode
{
public:
  ReleaseSkill(const std::string & name, const BT::NodeConfig & config, SkillRegistry & registry);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  [[nodiscard]] BT::NodeStatus release();

  SkillRegistry & m_registry;
  std::string m_skill;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__RELEASE_SKILL_HPP_
