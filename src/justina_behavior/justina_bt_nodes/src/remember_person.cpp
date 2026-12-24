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


#include "justina_bt_nodes/remember_person.hpp"

#include <string>
#include <vector>

namespace justina_bt_nodes
{

RememberPerson::RememberPerson(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::RosServiceNode<justina_interfaces::srv::RememberPerson>(name, config, params)
{
}

BT::PortsList RememberPerson::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("person_name", "What the person is called"),
      BT::InputPort<std::vector<float>>("face_embedding", "From PerceivePeople, mode register"),
      BT::InputPort<std::string>("role", "", "HOST, GUEST or OPERATOR"),
      BT::InputPort<std::string>("favorite_drink", "", "Knowledge id of the drink"),
      BT::InputPort<std::string>("description", "", "From PerceivePeople, mode describe"),
      BT::OutputPort<std::string>("person_id", "Name in the knowledge base"),
  });
}

bool RememberPerson::setRequest(Request::SharedPtr & request)
{
  const auto person = getInput<std::string>("person_name");
  const auto face = getInput<std::vector<float>>("face_embedding");
  if (!person || !face) {
    RCLCPP_ERROR(logger(), "%s: it takes a name and a face", name().c_str());
    return false;
  }
  request->name = *person;
  request->face_embedding = *face;
  request->role = getInput<std::string>("role").value_or("");
  request->favorite_drink = getInput<std::string>("favorite_drink").value_or("");
  request->description = getInput<std::string>("description").value_or("");
  return true;
}

BT::NodeStatus RememberPerson::onResponseReceived(const Response::SharedPtr & response)
{
  if (response->code == Response::NAME_TAKEN) {
    RCLCPP_WARN(logger(), "%s: somebody else has that name", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (response->code != Response::OK) {
    RCLCPP_WARN(logger(), "%s: the knowledge base rejected the person", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  setOutput("person_id", response->person_id);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus RememberPerson::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
