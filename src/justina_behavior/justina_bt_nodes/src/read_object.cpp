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

#include "justina_bt_nodes/read_object.hpp"

#include <string>

#include "justina_bt_nodes/detect_objects_action.hpp"

namespace justina_bt_nodes
{

ReadObject::ReadObject(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList ReadObject::providedPorts()
{
  return {
    BT::InputPort<justina_interfaces::msg::Detection>("object", "From LoopObjects"),
    BT::OutputPort<std::string>("object_id", "Its knowledge id"),
    BT::OutputPort<geometry_msgs::msg::PointStamped>("position", "Its center"),
  };
}

BT::NodeStatus ReadObject::tick()
{
  const auto object = getInput<justina_interfaces::msg::Detection>("object");
  if (!object) {
    throw BT::RuntimeError{"ReadObject: ", object.error()};
  }
  setOutput("object_id", object->detection.results.front().hypothesis.class_id);
  setOutput("position", centerOf(*object));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
