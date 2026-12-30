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
///
/// The client is shared by the nodes of the tree too, so the result of one node
/// may arrive while another one is spinning. Halting the first one then cancels
/// a Goal that is over, and rclcpp_action throws: that must not end the mission.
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
    }
    return BT::RosActionNode<ActionT>::tick();
  }

  void halt() override
  {
    try {
      BT::RosActionNode<ActionT>::halt();
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      this->onHalt();  // the Goal is over, with nothing to cancel
    }
  }

private:
  /// Upper bound on the time spent emptying the queue in one tick.
  static constexpr std::chrono::milliseconds kDrainBudget{5};
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__DRAINED_ACTION_NODE_HPP_
