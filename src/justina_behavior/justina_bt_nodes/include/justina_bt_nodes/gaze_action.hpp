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


#ifndef JUSTINA_BT_NODES__GAZE_ACTION_HPP_
#define JUSTINA_BT_NODES__GAZE_ACTION_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/gaze.hpp"

namespace BT
{

/// Lets a port of type PointStamped be written in the XML as "x;y;z", in
/// metres in the map frame.
template<>
geometry_msgs::msg::PointStamped convertFromString(StringView text);

}  // namespace BT

namespace justina_bt_nodes
{

/// Reads the name of a Gaze mode, e.g. "look_along_path"; std::nullopt for
/// anything else.
[[nodiscard]] std::optional<std::uint8_t> gazeModeFromString(std::string_view text);

/// Points the head with the Gaze Skill (/gaze).
///
///   <Gaze mode="look_along_path"/>
///   <Gaze mode="look_at_point" point="{object_point}"/>
///   <Gaze mode="track_person" person_id="{guest}" priority="2"/>
///
/// fixed, look_at_point and scan succeed when the head gets there. The other
/// modes run until they are halted, so they go in a Parallel next to the work
/// they serve. FAILURE when the target is lost or out of range, or another
/// Goal took the head; the code port says which.
class GazeAction : public SkillActionNode<justina_interfaces::action::Gaze>
{
public:
  static constexpr std::string_view kSkill{"gaze"};

  GazeAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__GAZE_ACTION_HPP_
