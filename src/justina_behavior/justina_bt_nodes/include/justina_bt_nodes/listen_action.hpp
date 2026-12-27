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


#ifndef JUSTINA_BT_NODES__LISTEN_ACTION_HPP_
#define JUSTINA_BT_NODES__LISTEN_ACTION_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/listen.hpp"

namespace justina_bt_nodes
{

/// Reads "free_text", "closed_set" or "yes_no" into a Listen mode;
/// std::nullopt for anything else.
[[nodiscard]] std::optional<std::uint8_t> listenModeFromString(std::string_view text);

/// Listens to one utterance with the Listen Skill (/hri/listen).
///
///   <Listen mode="closed_set" vocabulary="locations" entity_id="{place}"/>
///   <Listen mode="yes_no" entity_id="{answer}"/>
///   <Listen text="{command}"/>
///   <Listen text="{command}" vocabulary="objects locations"/>  names it may hear
///
/// SUCCESS only when Listen answers OK. TIMEOUT (nobody spoke) and NO_MATCH
/// are FAILURE, with the code on the code port, so the tree can ask again.
class ListenAction : public SkillActionNode<justina_interfaces::action::Listen>
{
public:
  static constexpr std::string_view kSkill{"listen"};

  ListenAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__LISTEN_ACTION_HPP_
