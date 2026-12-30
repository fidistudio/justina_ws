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

#ifndef JUSTINA_BT_NODES__CHOOSE_OBJECT_HPP_
#define JUSTINA_BT_NODES__CHOOSE_OBJECT_HPP_

#include <string>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "justina_interfaces/srv/compare_objects.hpp"

namespace justina_bt_nodes
{

/// Asks the knowledge base (/knowledge/compare_objects) which object is the biggest...
///
///   <AddObjects detections="{detections}" seen="{seen}" object_ids="{object_ids}"/>
///   <ChooseObject object_ids="{object_ids}" comparison="heaviest" display_name="{best}"/>
///
/// comparison is biggest, smallest, thinnest, heaviest or lightest. FAILURE if there are
/// no objects, or if the arena has no size or weight of any of them.
class ChooseObject : public BT::RosServiceNode<justina_interfaces::srv::CompareObjects>
{
public:
  ChooseObject(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setRequest(Request::SharedPtr & request) override;
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override;
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__CHOOSE_OBJECT_HPP_
