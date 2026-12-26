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

#ifndef JUSTINA_BT_NODES__PICK_ACTION_HPP_
#define JUSTINA_BT_NODES__PICK_ACTION_HPP_

#include <memory>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/pick.hpp"
#include "justina_interfaces/msg/detection.hpp"

namespace justina_bt_nodes
{

/// Pick's Goal for an object that DetectObjects found, with any arm.
[[nodiscard]] justina_interfaces::action::Pick::Goal pickGoalOf(
  const justina_interfaces::msg::Detection & detection);

/// Takes an object with the Manipulation Skill (/manipulation/pick).
///
///   <DetectObjects queries="coke" object="{coke}"/>
///   <Pick object="{coke}" arm_used="{arm}"/>
///
/// SUCCESS with the object in the gripper and the arm folded; otherwise
/// FAILURE, and the code port says why. Code 2, PLAN_FAILED, with an arm_used
/// says that the arm cannot get there close to the body: look to its side and try
/// with may_open_arm. Before any other try, detect the object again: the gripper
/// may have moved it.
class PickAction : public SkillActionNode<justina_interfaces::action::Pick>
{
public:
  static constexpr std::string_view kSkill{"manipulation"};

  PickAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__PICK_ACTION_HPP_
