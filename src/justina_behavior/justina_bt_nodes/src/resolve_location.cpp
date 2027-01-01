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


#include "justina_bt_nodes/resolve_location.hpp"

#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"

namespace justina_bt_nodes
{

ResolveLocation::ResolveLocation(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::Resolve>(name, config, params)
{
}

BT::PortsList ResolveLocation::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("spoken", "Id, name or alias of the place"),
      BT::InputPort<std::string>("kind", "location", "location or room"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Where to stand to reach it"),
      BT::OutputPort<geometry_msgs::msg::PointStamped>("surface", "On top of the furniture"),
      BT::OutputPort<std::string>("entity_id", "Knowledge id of the place"),
      BT::OutputPort<std::string>("display_name", "Name the robot says, e.g. white table"),
      BT::OutputPort<std::vector<std::string>>("shelves", "Ids of its shelves, if a cabinet"),
      BT::OutputPort<std::string>("location_class", "Such as table or container"),
  });
}

bool ResolveLocation::setRequest(Request::SharedPtr & request)
{
  const auto spoken = getInput<std::string>("spoken");
  if (!spoken || spoken->empty()) {
    RCLCPP_ERROR(logger(), "%s: no place to resolve", name().c_str());
    return false;
  }
  request->kind = getInput<std::string>("kind").value_or("location");
  request->spoken = *spoken;
  return true;
}

BT::NodeStatus ResolveLocation::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code != Response::OK || response->nav_poses.empty()) {
    RCLCPP_WARN(
      logger(), "%s: the knowledge base has no %s called '%s'", name().c_str(),
      getInput<std::string>("kind").value_or("location").c_str(),
      getInput<std::string>("spoken").value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (config().output_ports.contains("surface")) {
    if (!response->has_manip_frame) {
      RCLCPP_WARN(
        logger(), "%s: '%s' has no surface to take or leave objects", name().c_str(),
        response->entity_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PointStamped surface;
    surface.header = response->manip_frame.header;
    surface.point = response->manip_frame.pose.position;
    setOutput("surface", surface);
  }
  setOutput("pose", response->nav_poses.front());
  setOutput("entity_id", response->entity_id);
  setOutput("display_name", response->display_name);
  setOutput("shelves", response->shelf_ids);
  setOutput("location_class", response->location_class);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ResolveLocation::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
