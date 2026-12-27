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
      BT::OutputPort<std::string>("location", "Knowledge id of the best place to look"),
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
  return true;
}

BT::NodeStatus GetSearchPlan::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code != Response::OK || response->location_ids.empty()) {
    RCLCPP_WARN(
      logger(), "%s: the knowledge base does not know where '%s' usually is", name().c_str(),
      getInput<std::string>("object").value_or("").c_str());
    return BT::NodeStatus::FAILURE;
  }
  setOutput("location", response->location_ids.front());
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GetSearchPlan::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
