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

#ifndef JUSTINA_BT_NODES__ADJUST_BASE_ACTION_HPP_
#define JUSTINA_BT_NODES__ADJUST_BASE_ACTION_HPP_

#include <optional>
#include <string>

#include "justina_bt_nodes/drained_action_node.hpp"
#include "justina_interfaces/action/adjust_base.hpp"

namespace justina_bt_nodes
{

/// Moves the base up to 30 cm in a straight line, sideways too, without turning first
/// (AdjustBase, a behavior of Nav2 in justina_navigation).
///
///   <Fallback>
///     <AdjustBase goal="{pose}"/>
///     <NavigateTo goal="{pose}"/>
///   </Fallback>
///
/// FAILURE if the goal is farther or something is in the way: then it is for NavigateTo.
class AdjustBaseAction : public DrainedActionNode<justina_interfaces::action::AdjustBase>
{
public:
  AdjustBaseAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(
    BT::ActionNodeErrorCode error, const std::optional<WrappedResult> & result) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__ADJUST_BASE_ACTION_HPP_
