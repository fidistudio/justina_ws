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


#ifndef JUSTINA_BT_NODES__DRAINED_ACTION_NODE_HPP_
#define JUSTINA_BT_NODES__DRAINED_ACTION_NODE_HPP_

#include <chrono>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "behaviortree_ros2/bt_action_node.hpp"

namespace justina_bt_nodes
{

/// A BT::RosActionNode that empties its action client's queue on every tick.
///
/// RosActionNode spins the client's own executor once or twice per tick, and
/// rclcpp_action takes one message per spin, feedback before the Goal
/// response. Feedback is shared by every client of an action, so after any
/// other client (RViz) sends a Goal, a backlog of feedback is waiting; with
/// Nav2 publishing more than the node takes, the Goal response of the next
/// Goal is never taken and the node fails with SEND_GOAL_TIMEOUT.
template<class ActionT>
class DrainedActionNode : public BT::RosActionNode<ActionT>
{
public:
  using BT::RosActionNode<ActionT>::RosActionNode;

  BT::NodeStatus tick() override
  {
    if (this->client_instance_) {
      std::scoped_lock lock{BT::RosActionNode<ActionT>::getMutex()};
      this->client_instance_->callback_executor.spin_all(kDrainBudget);
      if (this->status() == BT::NodeStatus::IDLE &&
        !this->client_instance_->action_client->action_server_is_ready())
      {
        logWhatTheGraphSees();
      }
    }
    return BT::RosActionNode<ActionT>::tick();
  }

private:
  // TEMPORARY diagnostic for SERVER_UNREACHABLE: what this process's graph
  // sees of the action, next to what the client has matched. Remove before
  // merging.
  void logWhatTheGraphSees()
  {
    const auto node = this->node_.lock();
    if (!node) {
      return;
    }
    const std::string action = this->action_name_ + "/_action/";
    RCLCPP_WARN(
      node->get_logger(),
      "%s: %s not ready. This process sees servers: send_goal=%zu cancel_goal=%zu "
      "get_result=%zu; publishers: feedback=%zu status=%zu",
      this->name().c_str(), this->action_name_.c_str(),
      node->count_services(action + "send_goal"), node->count_services(action + "cancel_goal"),
      node->count_services(action + "get_result"), node->count_publishers(action + "feedback"),
      node->count_publishers(action + "status"));
  }

  /// Upper bound on the time spent emptying the queue in one tick.
  static constexpr std::chrono::milliseconds kDrainBudget{5};
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__DRAINED_ACTION_NODE_HPP_
