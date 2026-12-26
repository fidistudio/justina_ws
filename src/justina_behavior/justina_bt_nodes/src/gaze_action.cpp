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


#include "justina_bt_nodes/gaze_action.hpp"

#include <algorithm>
#include <array>
#include <string>
#include <utility>

#include "rclcpp/time.hpp"

namespace BT
{

template<>
geometry_msgs::msg::PointStamped convertFromString(StringView text)
{
  const auto parts = splitString(text, ';');
  if (parts.size() != 3) {
    throw RuntimeError("a point is written x;y;z, not '", text, "'");
  }
  geometry_msgs::msg::PointStamped point;
  point.header.frame_id = "map";
  point.point.x = convertFromString<double>(parts[0]);
  point.point.y = convertFromString<double>(parts[1]);
  point.point.z = convertFromString<double>(parts[2]);
  return point;
}

}  // namespace BT

namespace justina_bt_nodes
{

namespace
{

using Gaze = justina_interfaces::action::Gaze;

constexpr std::array<std::pair<std::string_view, std::uint8_t>, 7> kModes{{
  {"fixed", Gaze::Goal::FIXED},
  {"look_at_point", Gaze::Goal::LOOK_AT_POINT},
  {"track_person", Gaze::Goal::TRACK_PERSON},
  {"look_at_nav_goal", Gaze::Goal::LOOK_AT_NAV_GOAL},
  {"look_along_path", Gaze::Goal::LOOK_ALONG_PATH},
  {"scan", Gaze::Goal::SCAN},
  {"guide", Gaze::Goal::GUIDE},
}};

}  // namespace

std::optional<std::uint8_t> gazeModeFromString(std::string_view text)
{
  const auto mode = std::ranges::find(kModes, text, [](const auto & entry) {return entry.first;});
  if (mode == kModes.end()) {
    return std::nullopt;
  }
  return mode->second;
}

GazeAction::GazeAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<Gaze>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList GazeAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>(
        "mode", "fixed, look_at_point, track_person, look_at_nav_goal, look_along_path, scan "
        "or guide"),
      BT::InputPort<float>("pan", 0.0F, "fixed: radians, positive to the left"),
      BT::InputPort<float>("tilt", 0.0F, "fixed and scan: radians, positive upwards"),
      BT::InputPort<geometry_msgs::msg::PointStamped>("point", "look_at_point: x;y;z in map"),
      BT::InputPort<std::string>("person_id", "", "track_person and guide"),
      BT::InputPort<std::uint8_t>(
        "priority", Gaze::Goal::PRIORITY_NORMAL, "0 low, 1 normal, 2 high (conversation)"),
      BT::OutputPort<std::uint8_t>(
        "code", "Gaze result code: 0 SUCCEEDED, 1 TARGET_LOST, 2 PREEMPTED, 3 OUT_OF_RANGE"),
  });
}

bool GazeAction::setGoal(Goal & goal)
{
  const auto name = getInput<std::string>("mode").value_or("");
  const auto mode = gazeModeFromString(name);
  if (!mode) {
    RCLCPP_ERROR(logger(), "%s: unknown mode '%s'", this->name().c_str(), name.c_str());
    return false;
  }
  goal.mode = *mode;
  if (goal.mode == Goal::LOOK_AT_POINT) {
    const auto point = getInput<geometry_msgs::msg::PointStamped>("point");
    if (!point) {
      RCLCPP_ERROR(logger(), "%s: no point: %s", this->name().c_str(), point.error().c_str());
      return false;
    }
    goal.point = *point;
    // Points are in the map and do not move: with the time they were seen, TF
    // would not find one of more than 10 s ago.
    goal.point.header.stamp = rclcpp::Time{};
  }
  goal.pan = getInput<float>("pan").value_or(0.0F);
  goal.tilt = getInput<float>("tilt").value_or(0.0F);
  goal.person_id = getInput<std::string>("person_id").value_or("");
  goal.priority = getInput<std::uint8_t>("priority").value_or(Goal::PRIORITY_NORMAL);
  return true;
}

BT::NodeStatus GazeAction::onResultReceived(const WrappedResult & result)
{
  setOutput("code", result.result->code);
  if (result.result->code != Gaze::Result::SUCCEEDED) {
    RCLCPP_INFO(logger(), "%s: Gaze answered code %u", name().c_str(), result.result->code);
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GazeAction::onFailure(BT::ActionNodeErrorCode error)
{
  // Also when another Goal takes the head, which is normal.
  RCLCPP_WARN(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
