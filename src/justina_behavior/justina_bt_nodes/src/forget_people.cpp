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

#include "justina_bt_nodes/forget_people.hpp"

#include <string>

namespace justina_bt_nodes
{

ForgetPeople::ForgetPeople(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<std_srvs::srv::Trigger>(name, config, params)
{
}

BT::PortsList ForgetPeople::providedPorts()
{
  return providedBasicPorts({});
}

bool ForgetPeople::setRequest(Request::SharedPtr & /*request*/)
{
  return true;
}

BT::NodeStatus ForgetPeople::onResponseReceived(const Response::SharedPtr & response)
{
  return response->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus ForgetPeople::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
