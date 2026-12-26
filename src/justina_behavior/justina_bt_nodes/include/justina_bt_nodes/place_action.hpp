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

#ifndef JUSTINA_BT_NODES__PLACE_ACTION_HPP_
#define JUSTINA_BT_NODES__PLACE_ACTION_HPP_

#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/place.hpp"

namespace justina_bt_nodes
{

/// Leaves what the gripper holds on a surface with the Manipulation Skill
/// (/manipulation/place), in the first of the places that the arm reaches.
///
///   <PerceivePlacement mode="free_space" candidates="{places}"/>
///   <Place placements="{places}"/>
///
/// SUCCESS with the object on the surface and the arm folded; otherwise FAILURE,
/// and the code port says why. With code 1 or 2 nothing moved: look for other
/// places, or come closer.
class PlaceAction : public SkillActionNode<justina_interfaces::action::Place>
{
public:
  static constexpr std::string_view kSkill{"manipulation"};

  PlaceAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__PLACE_ACTION_HPP_
