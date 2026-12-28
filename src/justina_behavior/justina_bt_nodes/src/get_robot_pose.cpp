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

#include "justina_bt_nodes/get_robot_pose.hpp"

#include <string>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/logging.hpp"
// It reads the port when it is written in the XML.
#include "justina_bt_nodes/navigate_to_action.hpp"

namespace justina_bt_nodes
{

namespace
{

constexpr std::chrono::seconds kTimeout{1};
constexpr auto kMapFrame = "map";
constexpr auto kRobotFrame = "base_footprint";

}  // namespace

GetRobotPose::GetRobotPose(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<const tf2_ros::Buffer> tf)
: BT::StatefulActionNode{name, config},
  m_tf{std::move(tf)}
{
}

BT::PortsList GetRobotPose::providedPorts()
{
  return {BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Where it is, in the map")};
}

BT::NodeStatus GetRobotPose::onStart()
{
  m_deadline = std::chrono::steady_clock::now() + kTimeout;
  return onRunning();
}

BT::NodeStatus GetRobotPose::onRunning()
{
  try {
    const auto robot = m_tf->lookupTransform(kMapFrame, kRobotFrame, tf2::TimePointZero);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = kMapFrame;
    pose.pose.position.x = robot.transform.translation.x;
    pose.pose.position.y = robot.transform.translation.y;
    pose.pose.orientation = robot.transform.rotation;
    setOutput("pose", pose);
    return BT::NodeStatus::SUCCESS;
  } catch (const tf2::TransformException & error) {
    if (std::chrono::steady_clock::now() < m_deadline) {
      return BT::NodeStatus::RUNNING;
    }
    RCLCPP_ERROR(rclcpp::get_logger("executive"), "%s: %s", name().c_str(), error.what());
    return BT::NodeStatus::FAILURE;
  }
}

}  // namespace justina_bt_nodes
