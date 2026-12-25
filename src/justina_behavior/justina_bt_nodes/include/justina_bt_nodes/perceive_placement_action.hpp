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

#ifndef JUSTINA_BT_NODES__PERCEIVE_PLACEMENT_ACTION_HPP_
#define JUSTINA_BT_NODES__PERCEIVE_PLACEMENT_ACTION_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/perceive_placement.hpp"

namespace justina_bt_nodes
{

/// Reads the name of a PerceivePlacement mode, e.g. "free_seat"; std::nullopt
/// for anything else.
[[nodiscard]] std::optional<std::uint8_t> placementModeFromString(std::string_view text);

/// Asks the PerceivePlacement Skill (/perception/perceive_placement) where
/// something fits on what the camera sees.
///
///   <PerceivePlacement mode="next_to_category" category="drinks" pose="{place}"/>
///   <PerceivePlacement mode="free_seat" position="{seat}"/>
///
/// SUCCESS only when there is a place; otherwise FAILURE, with the reason on
/// the code port.
class PerceivePlacementAction
  : public SkillActionNode<justina_interfaces::action::PerceivePlacement>
{
public:
  static constexpr std::string_view kSkill{"perceive_placement"};

  PerceivePlacementAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__PERCEIVE_PLACEMENT_ACTION_HPP_
