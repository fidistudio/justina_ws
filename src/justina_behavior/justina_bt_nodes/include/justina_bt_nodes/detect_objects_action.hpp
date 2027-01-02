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

#ifndef JUSTINA_BT_NODES__DETECT_OBJECTS_ACTION_HPP_
#define JUSTINA_BT_NODES__DETECT_OBJECTS_ACTION_HPP_

#include <string>
#include <string_view>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "justina_bt_nodes/skill_action_node.hpp"
#include "justina_interfaces/action/detect_objects.hpp"

namespace justina_bt_nodes
{

/// Center of a detection, ready for Gaze's point port.
[[nodiscard]] geometry_msgs::msg::PointStamped centerOf(
  const justina_interfaces::msg::Detection & detection);

/// Looks once for objects with the DetectObjects Skill (/perception/detect_objects).
///
///   <DetectObjects queries="coke" position="{coke}"/>
///   <DetectObjects queries="coke" object="{coke}"/>
///   <DetectObjects queries="coke" surface="{surface}" position="{coke}"/>
///   <DetectObjects queries="drinks;snacks" detections="{objects}" count="{count}"/>
///
/// SUCCESS only when it finds something; otherwise FAILURE, with the code on
/// the code port, so the tree can look somewhere else. With surface, the point of
/// a piece of furniture from ResolveLocation, what is on other furniture counts as
/// not found. There is no WATCH mode: that one is for the Skills that follow an object.
class DetectObjectsAction : public SkillActionNode<justina_interfaces::action::DetectObjects>
{
public:
  static constexpr std::string_view kSkill{"detect_objects"};

  DetectObjectsAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
    SkillRegistry & registry);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__DETECT_OBJECTS_ACTION_HPP_
