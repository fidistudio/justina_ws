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


#ifndef JUSTINA_BT_NODES__RESOLVE_LOCATION_HPP_
#define JUSTINA_BT_NODES__RESOLVE_LOCATION_HPP_

#include <string>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_interfaces/srv/resolve.hpp"

namespace justina_bt_nodes
{

/// Asks the knowledge base (/knowledge/resolve) where a place is.
///
///   <ResolveLocation spoken="fridge" pose="{goal}" display_name="{place}"/>
///   <ResolveLocation kind="room" spoken="{room}" pose="{goal}"/>
///
/// spoken may be an id ("white_table"), a display name or an alias. pose is
/// the first navigation pose of the place, and surface a point on top of the
/// furniture. FAILURE if the base does not know the place, or if the tree asks
/// for the surface and it has none.
class ResolveLocation : public BT::RosServiceNode<justina_interfaces::srv::Resolve>
{
public:
  ResolveLocation(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setRequest(Request::SharedPtr & request) override;
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override;
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__RESOLVE_LOCATION_HPP_
