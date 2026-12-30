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

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/perceive_people.hpp"

namespace justina_bt_nodes
{

/// Name of a person for Gaze's person_id port: the one of the knowledge base
/// if the person was recognized, otherwise the track number.
[[nodiscard]] std::string idOf(const justina_interfaces::msg::Person & person);

/// Reads the name of a PerceivePeople mode, e.g. "register"; std::nullopt for
/// anything else.
[[nodiscard]] std::optional<std::uint8_t> peopleModeFromString(std::string_view text);

/// Asks the PerceivePeople Skill (/perception/perceive_people) about somebody.
///
///   <PerceivePeople timeout_s="10" person_id="{person}"/>
///   <Gaze mode="track_person" person_id="{person}"/>
///   <PerceivePeople mode="register" track_id="{person}" face_embedding="{face}"/>
///   <PerceivePeople mode="match" who="Alex"/>
///   <PerceivePeople mode="photo" track_id="{person}" photo="{photo}"/>
///
/// find waits for anybody, register learns a face for RememberPerson, match
/// recognizes the people that the knowledge base remembers and photo cuts one
/// person out of the image, for AskImage. SUCCESS when it saw
/// who it was asked for, the closest one first; otherwise FAILURE, with the
/// reason on the code port.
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
