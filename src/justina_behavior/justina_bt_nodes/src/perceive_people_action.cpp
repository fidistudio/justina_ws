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

#include "justina_bt_nodes/perceive_people_action.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"

namespace justina_bt_nodes
{

namespace
{

using PerceivePeople = justina_interfaces::action::PerceivePeople;
using People = std::vector<justina_interfaces::msg::Person>;

constexpr std::array<std::pair<std::string_view, std::uint8_t>, 4> kModes{{
  {"find", PerceivePeople::Goal::FIND},
  {"register", PerceivePeople::Goal::REGISTER},
  {"match", PerceivePeople::Goal::MATCH},
  {"describe", PerceivePeople::Goal::DESCRIBE},
}};

constexpr double kMiddle = 0.6;  // of the height of the head, about the hips

}  // namespace

std::string idOf(const justina_interfaces::msg::Person & person)
{
  return person.person_id.empty() ? std::to_string(person.track_id) : person.person_id;
}

std::optional<std::uint8_t> peopleModeFromString(std::string_view text)
{
  const auto mode = std::ranges::find(kModes, text, [](const auto & entry) {return entry.first;});
  if (mode == kModes.end()) {
    return std::nullopt;
  }
  return mode->second;
}

PerceivePeopleAction::PerceivePeopleAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<PerceivePeople>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList PerceivePeopleAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("mode", "find", "find, register, match or describe"),
      BT::InputPort<std::string>("who", "", "Name to look for; empty = anybody"),
      BT::InputPort<std::uint32_t>("track_id", 0U, "Track to look for; 0 = anybody"),
      BT::InputPort<float>("timeout_s", 0.0F, "How long to wait for somebody; 0 = its default"),
      BT::InputPort<bool>("want_attributes", false, "Also tell the colors of the clothes"),
      BT::OutputPort<People>("people", "Everybody it sees, the closest first"),
      BT::OutputPort<std::string>("person_id", "The closest one, for Gaze"),
      BT::OutputPort<geometry_msgs::msg::PointStamped>(
        "body", "The middle of the closest one, for Gaze: it shows the clothes"),
      BT::OutputPort<int>("count", "How many there are"),
      BT::OutputPort<std::vector<float>>("face_embedding", "register: for RememberPerson"),
      BT::OutputPort<std::string>("description", "describe: to say after the name"),
      BT::OutputPort<std::uint8_t>(
        "code", "PerceivePeople result code: 0 OK, 1 NOT_FOUND, 2 NO_FACE, 3 UNAVAILABLE"),
  });
}

bool PerceivePeopleAction::setGoal(Goal & goal)
{
  const auto modeName = getInput<std::string>("mode").value_or("");
  const auto mode = peopleModeFromString(modeName);
  if (!mode) {
    RCLCPP_ERROR(logger(), "%s: unknown mode '%s'", name().c_str(), modeName.c_str());
    return false;
  }
  goal.mode = *mode;
  goal.who = getInput<std::string>("who").value_or("");
  goal.track_id = getInput<std::uint32_t>("track_id").value_or(0U);
  goal.timeout_s = getInput<float>("timeout_s").value_or(0.0F);
  goal.want_attributes = getInput<bool>("want_attributes").value_or(false);
  return true;
}

BT::NodeStatus PerceivePeopleAction::onResultReceived(const WrappedResult & result)
{
  const auto & people = result.result->people;
  setOutput("code", result.result->code);
  setOutput("count", static_cast<int>(people.size()));
  setOutput("people", people);
  setOutput("face_embedding", result.result->face_embedding);
  setOutput("description", result.result->description);
  if (result.result->code != PerceivePeople::Result::OK || people.empty()) {
    RCLCPP_INFO(logger(), "%s: nobody, code %u", name().c_str(), result.result->code);
    return BT::NodeStatus::FAILURE;
  }
  setOutput("person_id", idOf(people.front()));
  geometry_msgs::msg::PointStamped body;
  body.header = people.front().pose.header;
  // Not the position: that is the mean of what the image shows of the torso.
  body.point = people.front().head;
  body.point.z *= kMiddle;
  setOutput("body", body);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus PerceivePeopleAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
