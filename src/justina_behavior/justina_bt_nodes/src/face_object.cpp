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

#include "justina_bt_nodes/face_object.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "rclcpp/logging.hpp"
// These read the ports when they are written in the XML.
#include "justina_bt_nodes/gaze_action.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"

namespace justina_bt_nodes
{

namespace
{

// m from the middle of the robot to the object, sideways. The shoulders are at
// 0.22: closer to the middle, the arm loses reach by crossing in front.
constexpr double kMinSide{0.10};
constexpr double kMaxSide{0.22};

}  // namespace

geometry_msgs::msg::PoseStamped poseFacing(
  const geometry_msgs::msg::Point & object, const geometry_msgs::msg::PoseStamped & place)
{
  const auto & turn = place.pose.orientation;
  const double yaw = 2.0 * std::atan2(turn.z, turn.w);
  // Unit vector to the left of the robot.
  const double leftX = -std::sin(yaw);
  const double leftY = std::cos(yaw);
  const double side = (object.x - place.pose.position.x) * leftX +
    (object.y - place.pose.position.y) * leftY;
  const double wanted = std::copysign(std::clamp(std::abs(side), kMinSide, kMaxSide), side);

  auto pose = place;
  pose.pose.position.x += (side - wanted) * leftX;
  pose.pose.position.y += (side - wanted) * leftY;
  return pose;
}

FaceObject::FaceObject(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList FaceObject::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("place", "Where to stand at the furniture"),
    BT::InputPort<geometry_msgs::msg::PointStamped>("position", "Center of the object"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Where to stand to take it"),
  };
}

BT::NodeStatus FaceObject::tick()
{
  const auto place = getInput<geometry_msgs::msg::PoseStamped>("place");
  const auto position = getInput<geometry_msgs::msg::PointStamped>("position");
  if (!place || !position || place->header.frame_id != position->header.frame_id) {
    RCLCPP_ERROR(
      rclcpp::get_logger("executive"), "%s: it needs a place and an object in the same frame",
      name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  setOutput("pose", poseFacing(position->point, *place));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
