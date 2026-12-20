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


#ifndef JUSTINA_BT_NODES__REGISTER_NODES_HPP_
#define JUSTINA_BT_NODES__REGISTER_NODES_HPP_

#include <memory>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/skill_registry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

/// Registers every node of this package in factory: PrepareSkill, Say,
/// Listen, NavigateTo and ResolveLocation. The ROS nodes create their clients
/// on node. registry is kept by reference, so it must outlive every tree the
/// factory creates.
void registerNodes(
  BT::BehaviorTreeFactory & factory, const std::shared_ptr<rclcpp::Node> & node,
  SkillRegistry & registry);

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__REGISTER_NODES_HPP_
