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

#ifndef JUSTINA_BT_NODES__PERCEIVE_PEOPLE_ACTION_HPP_
#define JUSTINA_BT_NODES__PERCEIVE_PEOPLE_ACTION_HPP_

#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/perceive_people.hpp"

namespace justina_bt_nodes
{

/// Name of a person for Gaze's person_id port: the one of the knowledge base
/// if the person was recognized, otherwise the track number.
[[nodiscard]] std::string idOf(const justina_interfaces::msg::Person & person);

/// Waits until the PerceivePeople Skill (/perception/perceive_people) sees somebody.
///
///   <PerceivePeople timeout_s="10" person_id="{person}"/>
///   <Gaze mode="track_person" person_id="{person}"/>
///
/// SUCCESS only when there is somebody, the closest one first; otherwise
/// FAILURE, with the code on the code port. Only mode FIND, the one that the
/// Skill has today.
class PerceivePeopleAction : public SkillActionNode<justina_interfaces::action::PerceivePeople>
{
public:
  static constexpr std::string_view kSkill{"perceive_people"};

  PerceivePeopleAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__PERCEIVE_PEOPLE_ACTION_HPP_
