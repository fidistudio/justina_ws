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

#include "justina_bt_nodes/choose_object.hpp"

#include <string>
#include <vector>

namespace justina_bt_nodes
{

ChooseObject::ChooseObject(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::CompareObjects>(name, config, params)
{
}

BT::PortsList ChooseObject::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::vector<std::string>>("object_ids", "From AddObjects"),
      BT::InputPort<std::string>(
        "comparison", "biggest, smallest, thinnest, heaviest or lightest"),
      BT::OutputPort<std::string>("display_name", "Name the robot says, e.g. chips"),
  });
}

bool ChooseObject::setRequest(Request::SharedPtr & request)
{
  request->type_ids = getInput<std::vector<std::string>>("object_ids").value_or(
    request->type_ids);
  request->comparison = getInput<std::string>("comparison").value_or("");
  return !request->type_ids.empty();
}

BT::NodeStatus ChooseObject::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code != Response::OK) {
    RCLCPP_WARN(logger(), "%s: the arena has no data to compare them", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(logger(), "%s: it is %s", name().c_str(), response->type_id.c_str());
  setOutput("display_name", response->display_name);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ChooseObject::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
