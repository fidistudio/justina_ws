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

#include "justina_bt_nodes/announce.hpp"

#include <utility>

#include "justina_bt_nodes/say_action.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

namespace
{

using std::chrono::steady_clock;

const rclcpp::Logger kLogger = rclcpp::get_logger("justina_bt_nodes.Announce");

constexpr std::chrono::seconds kTimeout{1};  // for an Active Skill to take the sentence

}  // namespace

Announce::Announce(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Client> client,
  SkillRegistry & registry)
: BT::StatefulActionNode(name, config),
  m_client{std::move(client)},
  m_registry{registry}
{
}

BT::PortsList Announce::providedPorts()
{
  return {
    BT::InputPort<std::string>("template_key", "", "PhraseBank key, e.g. object.picked"),
    BT::InputPort<std::string>("slots", "", "Template slots: key=value;key=value"),
    BT::InputPort<std::string>("text", "", "Free text, said when template_key is empty"),
  };
}

BT::NodeStatus Announce::onStart()
{
  auto goal = readSayGoal(*this);
  if (!goal) {
    return BT::NodeStatus::SUCCESS;
  }
  m_goal = *std::move(goal);
  m_response = {};
  m_isSkillActive = false;
  return advance();
}

BT::NodeStatus Announce::onRunning()
{
  return advance();
}

void Announce::onHalted()
{
}

BT::NodeStatus Announce::advance()
{
  if (!m_isSkillActive) {
    switch (m_registry.request(SayAction::kSkill, SkillState::Active)) {
      case RequestStatus::Pending:
        return BT::NodeStatus::RUNNING;
      case RequestStatus::Failed:
        RCLCPP_ERROR(kLogger, "%s: Say is not available", name().c_str());
        return BT::NodeStatus::SUCCESS;
      case RequestStatus::Done:
        break;
    }
    m_isSkillActive = true;
    m_deadline = steady_clock::now() + kTimeout;
  }
  if (!m_response.valid() && m_client->action_server_is_ready()) {
    send();
  }
  if (m_response.valid() &&
    m_response.wait_for(std::chrono::seconds{0}) == std::future_status::ready)
  {
    if (!m_response.get()) {
      RCLCPP_ERROR(kLogger, "%s: Say rejected the sentence", name().c_str());
    }
    return BT::NodeStatus::SUCCESS;
  }
  if (steady_clock::now() > m_deadline) {
    RCLCPP_ERROR(kLogger, "%s: Say does not answer", name().c_str());
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void Announce::send()
{
  // Without callbacks: this node may be gone before she finishes the sentence.
  m_response = m_client->async_send_goal(m_goal);
}

}  // namespace justina_bt_nodes
