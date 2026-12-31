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

#ifndef JUSTINA_BT_NODES__KEEP_OBJECTS_ON_HPP_
#define JUSTINA_BT_NODES__KEEP_OBJECTS_ON_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point.hpp"
#include "justina_interfaces/msg/detection.hpp"

namespace justina_bt_nodes
{

/// The objects on a table or a shelf: their center is over it, less than height above it
/// and less than radius from the point surface, measured on the floor. All in metres.
[[nodiscard]] std::vector<justina_interfaces::msg::Detection> objectsOn(
  const std::vector<justina_interfaces::msg::Detection> & objects,
  const geometry_msgs::msg::Point & surface, double radius, double height);

/// Leaves out the objects that are on other furniture, or on another shelf.
///
///   <ResolveLocation spoken="{shelf}" surface="{surface}"/>
///   <KeepObjectsOn objects="{objects}" surface="{surface}" radius="0.5"/>
///
/// It changes the list, and never fails: maybe none is left.
class KeepObjectsOn : public BT::SyncActionNode
{
public:
  KeepObjectsOn(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__KEEP_OBJECTS_ON_HPP_
