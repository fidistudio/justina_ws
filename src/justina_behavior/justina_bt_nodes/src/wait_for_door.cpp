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

#include "justina_bt_nodes/wait_for_door.hpp"

#include <cmath>

namespace justina_bt_nodes
{

namespace
{

constexpr double kHalfAngle = 0.17;  // rad, 10 degrees
constexpr int kClearScans = 5;  // half a second: somebody may cross while the door opens

}  // namespace

bool isWayClear(const sensor_msgs::msg::LaserScan & scan, double distance)
{
  int valid = 0;
  int clear = 0;
  double angle = scan.angle_min;
  for (const double range : scan.ranges) {
    // Too short, or not a number, is an error of the laser; infinity is that it saw nothing.
    if (std::abs(angle) <= kHalfAngle && range >= scan.range_min) {
      ++valid;
      clear += range > distance ? 1 : 0;
    }
    angle += scan.angle_increment;
  }
  return 2 * clear > valid;
}

WaitForDoor::WaitForDoor(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::StatefulActionNode{name, config},
  m_node{params.nh},
  m_topic{params.default_port_value}
{
}

BT::PortsList WaitForDoor::providedPorts()
{
  return {
    BT::InputPort<double>("distance", 1.2, "Metres; a closed door is closer"),
    BT::InputPort<double>("timeout_s", 0.0, "Give up after this; 0 = never"),
  };
}

BT::NodeStatus WaitForDoor::onStart()
{
  const auto distance = getInput<double>("distance");
  if (!distance) {
    throw BT::RuntimeError{"WaitForDoor: ", distance.error()};
  }
  m_clearScans = 0;
  m_start = std::chrono::steady_clock::now();
  m_subscription = m_node.lock()->create_subscription<LaserScan>(
    m_topic, rclcpp::SensorDataQoS{}, [this, distance = *distance](const LaserScan & scan) {
      m_clearScans = isWayClear(scan, distance) ? m_clearScans + 1 : 0;
    });
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForDoor::onRunning()
{
  if (m_clearScans >= kClearScans) {
    m_subscription.reset();
    return BT::NodeStatus::SUCCESS;
  }
  const std::chrono::duration<double> timeout{getInput<double>("timeout_s").value_or(0.0)};
  if (timeout.count() > 0.0 && std::chrono::steady_clock::now() - m_start > timeout) {
    m_subscription.reset();
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

}  // namespace justina_bt_nodes
