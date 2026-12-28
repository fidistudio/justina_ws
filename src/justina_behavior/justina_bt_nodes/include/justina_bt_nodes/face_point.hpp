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

#ifndef JUSTINA_BT_NODES__FACE_POINT_HPP_
#define JUSTINA_BT_NODES__FACE_POINT_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace justina_bt_nodes
{

/// Where to stand to look straight at a point from that far (m), on the way from
/// robot. A robot that is already closer only turns.
[[nodiscard]] geometry_msgs::msg::PoseStamped poseTowards(
  const geometry_msgs::msg::Point & point, const geometry_msgs::msg::PoseStamped & robot,
  double distance);

/// Where to stand to talk with a person.
///
///   <GetRobotPose pose="{robot}"/>
///   <FacePoint robot="{robot}" point="{position}" distance="1.2" pose="{goal}"/>
///
/// Without distance the robot turns where it is.
/// FAILURE if the robot and the point are not in the same frame.
class FacePoint : public BT::SyncActionNode
{
public:
  FacePoint(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__FACE_POINT_HPP_
