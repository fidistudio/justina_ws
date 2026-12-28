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

#include "justina_bt_nodes/update_object.hpp"

#include <string>

namespace justina_bt_nodes
{

using justina_interfaces::msg::ObjectSighting;

std::optional<std::uint8_t> ownershipFromString(std::string_view state)
{
  if (state == "at_location") {
    return ObjectSighting::OWNERSHIP_AT_LOCATION;
  }
  if (state == "held_by_robot") {
    return ObjectSighting::OWNERSHIP_HELD_BY_ROBOT;
  }
  if (state == "held_by_person") {
    return ObjectSighting::OWNERSHIP_HELD_BY_PERSON;
  }
  if (state == "missing") {
    return ObjectSighting::OWNERSHIP_UNKNOWN;
  }
  return std::nullopt;
}

UpdateObject::UpdateObject(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::UpdateObject>(name, config, params)
{
}

BT::PortsList UpdateObject::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("object", "Knowledge id of the object"),
      BT::InputPort<std::string>("state", "at_location, held_by_robot, held_by_person or missing"),
      BT::InputPort<std::string>("owner", "The place, the arm or the person"),
  });
}

bool UpdateObject::setRequest(Request::SharedPtr & request)
{
  const auto object = getInput<std::string>("object");
  const auto owner = getInput<std::string>("owner");
  const auto ownership = ownershipFromString(getInput<std::string>("state").value_or(""));
  if (!object || !owner || !ownership) {
    RCLCPP_ERROR(logger(), "%s: it takes an object, a state and an owner", name().c_str());
    return false;
  }
  request->sighting.type_id = *object;
  request->sighting.ownership = *ownership;
  request->sighting.owner_id = *owner;
  return true;
}

BT::NodeStatus UpdateObject::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code != Response::OK) {
    RCLCPP_WARN(logger(), "%s: not recorded: %s", name().c_str(), response->message.c_str());
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus UpdateObject::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_WARN(logger(), "%s: not recorded: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
