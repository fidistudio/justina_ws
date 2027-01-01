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

#ifndef JUSTINA_BT_NODES__ANNOUNCE_HPP_
#define JUSTINA_BT_NODES__ANNOUNCE_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_interfaces/action/say.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace justina_bt_nodes
{

/// Says a sentence as Say does, but the tree goes on while she talks:
///
///   <Announce template_key="object.picked" slots="object=coke"/>
///
/// SUCCESS once the Say Skill has the sentence in its queue, so what is said next, such as a
/// question, comes after it and never over it. It also succeeds, and logs why, if the sentence
/// could not be said: what it tells is already done. Halting it does not silence her.
///
/// Only for notices that nobody has to answer or obey. Use Say for a question, for what she
/// tells a person in front of her, and to ask for help or warn of a movement.
class Announce : public BT::StatefulActionNode
{
public:
  using Client = rclcpp_action::Client<justina_interfaces::action::Say>;

  /// The node of the client has to spin between ticks.
  Announce(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Client> client,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  [[nodiscard]] BT::NodeStatus advance();
  void send();

  std::shared_ptr<Client> m_client;
  SkillRegistry & m_registry;
  justina_interfaces::action::Say::Goal m_goal;
  std::shared_future<rclcpp_action::ClientGoalHandle<justina_interfaces::action::Say>::SharedPtr>
  m_response;  // valid once the Goal was sent
  std::chrono::steady_clock::time_point m_deadline;  // since the Skill is Active
  bool m_isSkillActive{false};
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__ANNOUNCE_HPP_
