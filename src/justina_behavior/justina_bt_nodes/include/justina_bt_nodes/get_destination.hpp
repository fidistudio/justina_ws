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

#ifndef JUSTINA_BT_NODES__GET_DESTINATION_HPP_
#define JUSTINA_BT_NODES__GET_DESTINATION_HPP_

#include <string>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "justina_interfaces/srv/get_destination.hpp"

namespace justina_bt_nodes
{

/// Asks the knowledge base (/knowledge/get_destination) where an object goes when she
/// tidies up.
///
///   <GetDestination object="coke" location="{to}" location_name="{to_name}"
///                   similar="{similar}"/>
///
/// In a cabinet it is a shelf, so UpdateObject has to know first what is on each one.
/// FAILURE if the object has no place.
class GetDestination : public BT::RosServiceNode<justina_interfaces::srv::GetDestination>
{
public:
  GetDestination(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setRequest(Request::SharedPtr & request) override;
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override;
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__GET_DESTINATION_HPP_
