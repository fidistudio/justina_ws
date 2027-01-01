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

#include "justina_bt_nodes/perceive_placement_action.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_interfaces/msg/arm.hpp"

namespace justina_bt_nodes
{

namespace
{

using PerceivePlacement = justina_interfaces::action::PerceivePlacement;
using Arm = justina_interfaces::msg::Arm;
using Pose = geometry_msgs::msg::PoseStamped;

constexpr std::array<std::pair<std::string_view, std::uint8_t>, 4> kModes{{
  {"free_space", PerceivePlacement::Goal::FREE_SPACE},
  {"next_to_category", PerceivePlacement::Goal::NEXT_TO_CATEGORY},
  {"free_seat", PerceivePlacement::Goal::FREE_SEAT},
  {"into_container", PerceivePlacement::Goal::INTO_CONTAINER},
}};

}  // namespace

std::optional<std::uint8_t> placementModeFromString(std::string_view text)
{
  const auto mode = std::ranges::find(kModes, text, [](const auto & entry) {return entry.first;});
  if (mode == kModes.end()) {
    return std::nullopt;
  }
  return mode->second;
}

PerceivePlacementAction::PerceivePlacementAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<PerceivePlacement>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList PerceivePlacementAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>(
        "mode", "free_space", "free_space, next_to_category, free_seat or into_container"),
      BT::InputPort<std::string>("category", "", "next_to_category: such as drinks"),
      BT::InputPort<std::string>("location", "", "floor_here = the floor; empty = any surface"),
      BT::InputPort<geometry_msgs::msg::PointStamped>(
        "surface", "Only a surface as high as this point of the map; without it, any"),
      BT::InputPort<std::vector<double>>(
        "size", std::vector<double>{}, "Of the object, x;y;z in metres; empty = a can or a bottle"),
      BT::InputPort<std::string>(
        "arm_used", "", "left_arm or right_arm: look in front of it; empty = of the robot"),
      BT::OutputPort<Pose>("pose", "Where the base of the object goes, the best place"),
      BT::OutputPort<geometry_msgs::msg::PointStamped>("position", "The same place, for Gaze"),
      BT::OutputPort<std::vector<Pose>>("candidates", "Every place found, best first"),
      BT::OutputPort<std::uint8_t>(
        "code", "PerceivePlacement result code: 0 OK, 1 NO_SURFACE, 2 NO_SPACE, 3 UNAVAILABLE"),
  });
}

bool PerceivePlacementAction::setGoal(Goal & goal)
{
  const auto modeName = getInput<std::string>("mode").value_or("");
  const auto mode = placementModeFromString(modeName);
  if (!mode) {
    RCLCPP_ERROR(logger(), "%s: unknown mode '%s'", name().c_str(), modeName.c_str());
    return false;
  }
  const auto size = getInput<std::vector<double>>("size").value_or(std::vector<double>{});
  if (!size.empty() && size.size() != 3) {
    RCLCPP_ERROR(logger(), "%s: size must be x;y;z", name().c_str());
    return false;
  }
  goal.mode = *mode;
  goal.category = getInput<std::string>("category").value_or("");
  goal.location_id = getInput<std::string>("location").value_or("");
  if (const auto surface = getInput<geometry_msgs::msg::PointStamped>("surface")) {
    goal.height = static_cast<float>(surface->point.z);
  }
  const auto arm = getInput<std::string>("arm_used").value_or("");
  goal.arm.value = arm == "left_arm" ? Arm::LEFT :
    arm == "right_arm" ? Arm::RIGHT : Arm::ANY;
  if (!size.empty()) {
    goal.footprint.x = size[0];
    goal.footprint.y = size[1];
    goal.footprint.z = size[2];
  }
  return true;
}

BT::NodeStatus PerceivePlacementAction::onResultReceived(const WrappedResult & result)
{
  const auto & candidates = result.result->candidates;
  setOutput("code", result.result->code);
  setOutput("candidates", candidates);
  if (result.result->code != PerceivePlacement::Result::OK || candidates.empty()) {
    RCLCPP_INFO(logger(), "%s: no place, code %u", name().c_str(), result.result->code);
    return BT::NodeStatus::FAILURE;
  }
  const auto & best = candidates.front();
  geometry_msgs::msg::PointStamped position;
  position.header = best.header;
  position.point = best.pose.position;
  setOutput("pose", best);
  setOutput("position", position);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus PerceivePlacementAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
