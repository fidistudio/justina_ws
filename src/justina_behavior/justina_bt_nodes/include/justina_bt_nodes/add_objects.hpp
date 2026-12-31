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

#ifndef JUSTINA_BT_NODES__ADD_OBJECTS_HPP_
#define JUSTINA_BT_NODES__ADD_OBJECTS_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "justina_interfaces/msg/detection.hpp"

namespace justina_bt_nodes
{

/// Adds to seen the objects of a view that are not there yet. Each object of the view is
/// at most one of those seen before, the closest one, so two cans side by side are two.
/// Of the same object it keeps the view with the best score.
void addNewObjects(
  std::vector<justina_interfaces::msg::Detection> & seen,
  const std::vector<justina_interfaces::msg::Detection> & view);

/// Counts the objects of several views of the same furniture, each one once.
///
///   <DetectObjects queries="drinks" detections="{detections}"/>
///   <AddObjects detections="{detections}" seen="{seen}" count="{count}"/>
///
/// seen has the objects so far, for LoopObjects, count how many and object_ids their types,
/// each one once. It never fails.
class AddObjects : public BT::SyncActionNode
{
public:
  AddObjects(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__ADD_OBJECTS_HPP_
