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

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace justina_bt_nodes
{

/// Where to stand to take an object: at the place, as close to the furniture
/// and turned the same, but sideways until the object is in front of the
/// nearest arm. It stays at the place if the object already is.
[[nodiscard]] geometry_msgs::msg::PoseStamped poseFacing(
  const geometry_msgs::msg::Point & object, const geometry_msgs::msg::PoseStamped & place);

/// Moves the pose of a place in front of an object.
///
///   <ResolveLocation spoken="white_table" pose="{place}"/>
///   <DetectObjects queries="coke" position="{position}"/>
///   <FaceObject place="{place}" position="{position}" pose="{goal}"/>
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
