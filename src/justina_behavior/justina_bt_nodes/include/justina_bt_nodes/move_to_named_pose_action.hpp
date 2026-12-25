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

#ifndef JUSTINA_BT_NODES__MOVE_TO_NAMED_POSE_ACTION_HPP_
#define JUSTINA_BT_NODES__MOVE_TO_NAMED_POSE_ACTION_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/move_to_named_pose.hpp"

namespace justina_bt_nodes
{

/// Reads which arm a Goal uses: "any", "left", "right" or "both"; std::nullopt
/// for anything else.
[[nodiscard]] std::optional<std::uint8_t> armFromString(std::string_view text);

/// Takes the arms and the torso to a pose of justina_bringup/config/poses.yaml
/// with the Manipulation Skill.
///
///   <MoveToNamedPose pose="greet"/>
///   <MoveToNamedPose pose="ready" arm="left"/>
///
/// FAILURE when it does not get there; the code port says why.
class MoveToNamedPoseAction
  : public SkillActionNode<justina_interfaces::action::MoveToNamedPose>
{
public:
  static constexpr std::string_view kSkill{"manipulation"};

  MoveToNamedPoseAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__MOVE_TO_NAMED_POSE_ACTION_HPP_
