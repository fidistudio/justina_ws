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

#ifndef JUSTINA_BT_NODES__FACE_OBJECT_HPP_
#define JUSTINA_BT_NODES__FACE_OBJECT_HPP_

#include <string>
#include <string_view>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace justina_bt_nodes
{

/// Where to stand to take an object: at the place, as close to the furniture
/// and turned the same, but sideways until the object is in front of the
/// nearest arm, or of the one given (left_arm or right_arm). It stays at the
/// place if the object already is. With a distance (m), the object is that
/// far ahead, but never much closer to the furniture than the place.
[[nodiscard]] geometry_msgs::msg::PoseStamped poseFacing(
  const geometry_msgs::msg::Point & object, const geometry_msgs::msg::PoseStamped & place,
  std::string_view arm = {}, double distance = 0.0);

/// A point next to the object, away from the middle of the robot at that pose.
[[nodiscard]] geometry_msgs::msg::PointStamped pointBeside(
  const geometry_msgs::msg::PointStamped & object, const geometry_msgs::msg::PoseStamped & robot);

/// Moves the pose of a place in front of an object.
///
///   <ResolveLocation spoken="white_table" pose="{place}"/>
///   <DetectObjects queries="coke" position="{position}"/>
///   <FaceObject place="{place}" position="{position}" pose="{goal}" beside="{beside}"/>
///
/// beside is a point next to the object, on the side of the arm that will take
/// it: looking there, the camera sees both. To leave an object, position is the
/// free place, arm_used the arm that holds it and distance the room it needs
/// to pass over the edge.
///
/// FAILURE if the place and the object are not in the same frame.
class FaceObject : public BT::SyncActionNode
{
public:
  FaceObject(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__FACE_OBJECT_HPP_
