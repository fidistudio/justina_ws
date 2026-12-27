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
// m from the object to where the head looks while the arm moves: some 15 degrees,
// so the object stays in the image.
constexpr double kBeside{0.15};
// m closer to the furniture than its pose, whatever the distance to the object.
constexpr double kMaxCloser{0.08};

/// Unit vector to the front of the robot.
[[nodiscard]] geometry_msgs::msg::Point frontOf(const geometry_msgs::msg::PoseStamped & robot)
{
  const auto & turn = robot.pose.orientation;
  const double yaw = 2.0 * std::atan2(turn.z, turn.w);
  geometry_msgs::msg::Point front;
  front.x = std::cos(yaw);
  front.y = std::sin(yaw);
  return front;
}

/// Unit vector to the left of the robot.
[[nodiscard]] geometry_msgs::msg::Point leftOf(const geometry_msgs::msg::PoseStamped & robot)
{
  const auto front = frontOf(robot);
  geometry_msgs::msg::Point left;
  left.x = -front.y;
  left.y = front.x;
  return left;
}

/// m from the middle of the robot to the object, along a direction.
[[nodiscard]] double distanceAlong(
  const geometry_msgs::msg::Point & direction, const geometry_msgs::msg::Point & object,
  const geometry_msgs::msg::PoseStamped & robot)
{
  return (object.x - robot.pose.position.x) * direction.x +
         (object.y - robot.pose.position.y) * direction.y;
}

}  // namespace

geometry_msgs::msg::PoseStamped poseFacing(
  const geometry_msgs::msg::Point & object, const geometry_msgs::msg::PoseStamped & place,
  std::string_view arm, double distance)
{
  const auto left = leftOf(place);
  const double side = distanceAlong(left, object, place);
  const double wanted =
    arm == "left_arm" ? std::clamp(side, kMinSide, kMaxSide) :
    arm == "right_arm" ? std::clamp(side, -kMaxSide, -kMinSide) :
    std::copysign(std::clamp(std::abs(side), kMinSide, kMaxSide), side);

  const auto front = frontOf(place);
  const double back = distance > 0.0 ?
    std::max(distance - distanceAlong(front, object, place), -kMaxCloser) : 0.0;

  auto pose = place;
  pose.pose.position.x += (side - wanted) * left.x - back * front.x;
  pose.pose.position.y += (side - wanted) * left.y - back * front.y;
  return pose;
}

geometry_msgs::msg::PointStamped pointBeside(
  const geometry_msgs::msg::PointStamped & object, const geometry_msgs::msg::PoseStamped & robot)
{
  const auto left = leftOf(robot);
  const double distance = std::copysign(kBeside, distanceAlong(left, object.point, robot));
  auto beside = object;
  beside.point.x += distance * left.x;
  beside.point.y += distance * left.y;
  return beside;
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
    BT::InputPort<std::string>("arm_used", "", "left_arm or right_arm; empty = the nearest one"),
    BT::InputPort<double>("distance", 0.0, "m to the object; 0 = the ones from the place"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Where to stand to take it"),
    BT::OutputPort<geometry_msgs::msg::PointStamped>("beside", "Where to look meanwhile"),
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
  const auto pose = poseFacing(
    position->point, *place, getInput<std::string>("arm_used").value_or(""),
    getInput<double>("distance").value_or(0.0));
  setOutput("pose", pose);
  setOutput("beside", pointBeside(*position, pose));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
