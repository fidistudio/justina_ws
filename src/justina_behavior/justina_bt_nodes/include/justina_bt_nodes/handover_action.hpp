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

#ifndef JUSTINA_BT_NODES__HANDOVER_ACTION_HPP_
#define JUSTINA_BT_NODES__HANDOVER_ACTION_HPP_

#include <memory>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/handover.hpp"

namespace justina_bt_nodes
{

/// Receives a bag from a person, or leaves it on the floor, with the Manipulation Skill
/// (/manipulation/handover). `step` tells when to speak: she says that her hand is ready
/// with "ready", and warns that it is going to close with "detected".
///
///   <Handover direction="receive" step="{step}"/>
///   ...
///   <Handover direction="drop"/>
///   <BackUp distance="0.3"/>      <!-- before folding the arm -->
///
/// receive ends with SUCCESS with the bag in the hand, and with FAILURE if nobody puts one
/// there. From then on the arm stays in front of the robot, also with MoveToNamedPose.
class HandoverAction : public SkillActionNode<justina_interfaces::action::Handover>
{
public:
  static constexpr std::string_view kSkill{"manipulation"};

  HandoverAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__HANDOVER_ACTION_HPP_
