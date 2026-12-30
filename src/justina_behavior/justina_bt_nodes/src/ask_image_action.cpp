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

#include "justina_bt_nodes/ask_image_action.hpp"

#include <cstdint>
#include <string>

#include "sensor_msgs/msg/image.hpp"

namespace justina_bt_nodes
{

using AskImage = justina_interfaces::action::AskImage;

AskImageAction::AskImageAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<AskImage>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList AskImageAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<sensor_msgs::msg::Image>("image", "Such as the photo of PerceivePeople"),
      BT::InputPort<std::string>("question", "What to ask about it, in English"),
      BT::OutputPort<std::string>("answer", "One phrase, for Say"),
      BT::OutputPort<std::uint8_t>("code", "AskImage result code: 0 OK, 1 UNAVAILABLE"),
  });
}

bool AskImageAction::setGoal(Goal & goal)
{
  const auto image = getInput<sensor_msgs::msg::Image>("image");
  const auto question = getInput<std::string>("question");
  if (!image || !question) {
    RCLCPP_ERROR(logger(), "%s: it needs an image and a question", name().c_str());
    return false;
  }
  goal.image = *image;
  goal.question = *question;
  return true;
}

BT::NodeStatus AskImageAction::onResultReceived(const WrappedResult & result)
{
  setOutput("code", result.result->code);
  setOutput("answer", result.result->answer);
  return result.result->code == AskImage::Result::OK ? BT::NodeStatus::SUCCESS :
         BT::NodeStatus::FAILURE;
}

BT::NodeStatus AskImageAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
