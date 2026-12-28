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

#include "justina_bt_nodes/face_point.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "rclcpp/logging.hpp"
// These read the ports when they are written in the XML.
#include "justina_bt_nodes/gaze_action.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"

namespace justina_bt_nodes
{

geometry_msgs::msg::PoseStamped poseTowards(
  const geometry_msgs::msg::Point & point, const geometry_msgs::msg::PoseStamped & robot,
  double distance)
{
  const double x = point.x - robot.pose.position.x;
  const double y = point.y - robot.pose.position.y;
  const double yaw = std::atan2(y, x);
  const double ahead = std::max(std::hypot(x, y) - distance, 0.0);

  auto pose = robot;
  pose.pose.position.x += ahead * std::cos(yaw);
  pose.pose.position.y += ahead * std::sin(yaw);
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = std::sin(0.5 * yaw);
  pose.pose.orientation.w = std::cos(0.5 * yaw);
  return pose;
}

FacePoint::FacePoint(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList FacePoint::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("robot", "Where the robot is"),
    BT::InputPort<geometry_msgs::msg::PointStamped>("point", "What to look at"),
    BT::InputPort<double>("distance", "m from the point; without it, the robot only turns"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Where to stand, for NavigateTo"),
  };
}

BT::NodeStatus FacePoint::tick()
{
  const auto robot = getInput<geometry_msgs::msg::PoseStamped>("robot");
  const auto point = getInput<geometry_msgs::msg::PointStamped>("point");
  if (!robot || !point || robot->header.frame_id != point->header.frame_id) {
    RCLCPP_ERROR(
      rclcpp::get_logger("executive"), "%s: it needs the robot and a point in the same frame",
      name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  const auto distance =
    getInput<double>("distance").value_or(std::numeric_limits<double>::infinity());
  setOutput("pose", poseTowards(point->point, *robot, distance));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
