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

#include "justina_bt_nodes/wait_for_call.hpp"

namespace justina_bt_nodes
{

WaitForCall::WaitForCall(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::StatefulActionNode{name, config},
  m_node{params.nh},
  m_topic{params.default_port_value}
{
}

BT::NodeStatus WaitForCall::onStart()
{
  const auto node = m_node.lock();
  m_isCalled = false;
  m_subscription = node->create_subscription<Attention>(
    m_topic, rclcpp::QoS{1}, [this, logger = node->get_logger()](const Attention & call) {
      RCLCPP_INFO(logger, "somebody calls: '%s'", call.phrase.c_str());
      m_isCalled = true;
    });
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForCall::onRunning()
{
  if (!m_isCalled) {
    return BT::NodeStatus::RUNNING;
  }
  m_subscription.reset();
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
