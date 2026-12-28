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

#ifndef JUSTINA_BT_NODES__WAIT_FOR_DOOR_HPP_
#define JUSTINA_BT_NODES__WAIT_FOR_DOOR_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace justina_bt_nodes
{

/// Tells whether nothing blocks the way in front of the robot: most of the beams within 10
/// degrees of its front see farther than distance (metres).
[[nodiscard]] bool isWayClear(const sensor_msgs::msg::LaserScan & scan, double distance);

/// Waits, with the laser, until the door in front of the robot is open.
///
///   <WaitForDoor distance="1.2" timeout_s="2"/>
///
/// Any wide thing closer than distance is a closed door, so use it only where there is
/// one. FAILURE after timeout_s; with 0 it waits as long as it takes.
class WaitForDoor : public BT::StatefulActionNode
{
public:
  WaitForDoor(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {m_subscription.reset();}

private:
  using LaserScan = sensor_msgs::msg::LaserScan;

  rclcpp::Node::WeakPtr m_node;
  std::string m_topic;
  rclcpp::Subscription<LaserScan>::SharedPtr m_subscription;  // only while it waits
  int m_clearScans{0};  // in a row
  std::chrono::steady_clock::time_point m_start;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__WAIT_FOR_DOOR_HPP_
