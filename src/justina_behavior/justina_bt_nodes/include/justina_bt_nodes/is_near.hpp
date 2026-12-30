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

#ifndef JUSTINA_BT_NODES__IS_NEAR_HPP_
#define JUSTINA_BT_NODES__IS_NEAR_HPP_

#include <string>

#include "behaviortree_cpp/condition_node.h"

namespace justina_bt_nodes
{

/// SUCCESS if two poses of the map are less than distance apart, whatever their headings.
///
///   <GetRobotPose pose="{here}"/>
///   <IsNear pose="{here}" place="{goal}" distance="1.5"/>
class IsNear : public BT::ConditionNode
{
public:
  IsNear(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__IS_NEAR_HPP_
