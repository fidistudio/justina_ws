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

#include "justina_bt_nodes/is_holding.hpp"

#include <algorithm>
#include <string>

namespace justina_bt_nodes
{

namespace
{

constexpr std::chrono::seconds kTimeout{1};

}  // namespace

IsHolding::IsHolding(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, config),
  // Transient local: the last status comes even if it was published before.
  m_subscription{params.nh.lock()->create_subscription<Status>(
      params.default_port_value, rclcpp::QoS{1}.transient_local(),
      [this](const Status & status) {m_status = status;})}
{
}

BT::PortsList IsHolding::providedPorts()
{
  return {
    BT::InputPort<std::string>("object", "", "Knowledge id of the object; empty = any"),
    BT::OutputPort<std::string>("arm_used", "The arm that holds it: left_arm or right_arm"),
  };
}

BT::NodeStatus IsHolding::onStart()
{
  m_deadline = std::chrono::steady_clock::now() + kTimeout;
  return onRunning();
}

BT::NodeStatus IsHolding::onRunning()
{
  if (!m_status) {
    return std::chrono::steady_clock::now() < m_deadline ?
           BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
  }
  const auto object = getInput<std::string>("object").value_or("");
  const auto arm = std::ranges::find_if(
    m_status->arms, [&object](const justina_interfaces::msg::ArmStatus & candidate) {
      return object.empty() ? !candidate.holding.empty() : candidate.holding == object;
    });
  if (arm == m_status->arms.end()) {
    return BT::NodeStatus::FAILURE;
  }
  setOutput("arm_used", arm->name);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
