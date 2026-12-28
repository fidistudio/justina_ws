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

#ifndef JUSTINA_BT_NODES__UPDATE_OBJECT_HPP_
#define JUSTINA_BT_NODES__UPDATE_OBJECT_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "justina_interfaces/srv/update_object.hpp"

namespace justina_bt_nodes
{

/// Reads "at_location", "held_by_robot", "held_by_person" or "missing" as an
/// ownership of ObjectSighting; std::nullopt if unknown.
[[nodiscard]] std::optional<std::uint8_t> ownershipFromString(std::string_view state);

/// Tells the knowledge base (/knowledge/update_object) where an object is now.
///
///   <UpdateObject object="coke" state="at_location" owner="desk"/>
///   <UpdateObject object="coke" state="held_by_robot" owner="left_arm"/>
///   <UpdateObject object="coke" state="missing" owner="desk"/>
///
/// missing says that it is not at that place, and then object may be a category.
/// It is only a hint for the next search, so a Task goes on without it: SUCCESS even
/// if the knowledge base rejects it or does not answer, with a warning.
class UpdateObject : public BT::RosServiceNode<justina_interfaces::srv::UpdateObject>
{
public:
  UpdateObject(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setRequest(Request::SharedPtr & request) override;
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override;
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__UPDATE_OBJECT_HPP_
