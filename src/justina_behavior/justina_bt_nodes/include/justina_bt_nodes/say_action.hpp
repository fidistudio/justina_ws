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


#ifndef JUSTINA_BT_NODES__SAY_ACTION_HPP_
#define JUSTINA_BT_NODES__SAY_ACTION_HPP_

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "diagnostic_msgs/msg/key_value.hpp"
#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/say.hpp"

namespace justina_bt_nodes
{

/// Parses "location=kitchen;name=Ana" into Say slots; std::nullopt if a
/// pair has no '=' or an empty key. An empty text gives no slots.
[[nodiscard]] std::optional<std::vector<diagnostic_msgs::msg::KeyValue>> parseSlots(
  std::string_view text);

/// The Goal in the ports template_key, slots, text and interrupt of a node; std::nullopt, and an
/// error in the log, if slots is malformed.
[[nodiscard]] std::optional<justina_interfaces::action::Say::Goal> readSayGoal(
  const BT::TreeNode & node);

/// Says a PhraseBank template, or free text, with the Say Skill (/hri/say).
///
///   <Say template_key="plan.goto" slots="location=kitchen"/>
///   <Say text="Hello."/>
///
/// SUCCESS once the sentence was played; to go on while she talks, use Announce. A
/// template the Skill cannot render still succeeds (the Skill says its fallback) but is logged.
class SayAction : public SkillActionNode<justina_interfaces::action::Say>
{
public:
  static constexpr std::string_view kSkill{"say"};

  SayAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__SAY_ACTION_HPP_
