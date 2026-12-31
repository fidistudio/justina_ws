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

#include "justina_bt_nodes/get_destination.hpp"

#include <string>

namespace justina_bt_nodes
{

GetDestination::GetDestination(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::GetDestination>(name, config, params)
{
}

BT::PortsList GetDestination::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("object", "Id, name or alias of the object"),
      BT::OutputPort<std::string>("object_name", "Name the robot says, also if it fails"),
      BT::OutputPort<std::string>("location", "Knowledge id of the place, maybe a shelf"),
      BT::OutputPort<std::string>("within_reach", "Where she can leave it: location or, if the "
        "arm does not reach that shelf, another one"),
      BT::OutputPort<std::string>("location_name", "Name the robot says"),
      BT::OutputPort<std::string>("similar", "What is already there; empty if nothing"),
  });
}

bool GetDestination::setRequest(Request::SharedPtr & request)
{
  request->object = getInput<std::string>("object").value_or("");
  return !request->object.empty();
}

BT::NodeStatus GetDestination::onResponseReceived(const Response::SharedPtr & response)
{
  setOutput("object_name", response->object_name);
  if (response->code != Response::OK) {
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(
    logger(), "%s: %s goes to %s", name().c_str(), response->object_name.c_str(),
    response->location_id.c_str());
  setOutput("location", response->location_id);
  setOutput("within_reach", response->within_reach_id);
  setOutput("location_name", response->location_name);
  setOutput("similar", response->similar_name);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GetDestination::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
