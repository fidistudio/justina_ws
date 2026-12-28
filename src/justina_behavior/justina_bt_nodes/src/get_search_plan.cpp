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

#include "justina_bt_nodes/get_search_plan.hpp"

#include <string>
#include <vector>

namespace justina_bt_nodes
{

GetSearchPlan::GetSearchPlan(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::SearchPlan>(name, config, params)
{
}

BT::PortsList GetSearchPlan::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("object", "Id, name or alias of an object or a category"),
      BT::InputPort<std::string>("room", "", "Only places of this room; empty = any"),
      BT::InputPort<bool>("needs_surface", false, "Only places where she can take it"),
      BT::OutputPort<std::vector<std::string>>("locations", "Knowledge ids, best place first"),
  });
}

bool GetSearchPlan::setRequest(Request::SharedPtr & request)
{
  const auto object = getInput<std::string>("object");
  if (!object || object->empty()) {
    RCLCPP_ERROR(logger(), "%s: no object to look for", name().c_str());
    return false;
  }
  request->object_or_category = *object;
  request->room = getInput<std::string>("room").value_or("");
  request->needs_surface = getInput<bool>("needs_surface").value_or(false);
  return true;
}

BT::NodeStatus GetSearchPlan::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code != Response::OK || response->location_ids.empty()) {
    RCLCPP_WARN(
      logger(), "%s: the knowledge base does not know where to look for '%s'", name().c_str(),
      getInput<std::string>("object").value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  setOutput("locations", response->location_ids);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GetSearchPlan::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
