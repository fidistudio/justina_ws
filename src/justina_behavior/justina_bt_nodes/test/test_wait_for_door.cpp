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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/wait_for_door.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

/// A scan of +-90 degrees, one beam per degree, that sees everything at 0.8 m.
sensor_msgs::msg::LaserScan closedDoor()
{
  sensor_msgs::msg::LaserScan scan;
  scan.angle_min = -1.5708F;
  scan.angle_increment = 0.0174533F;
  scan.range_min = 0.06F;
  scan.ranges.assign(181, 0.8F);
  return scan;
}

/// Puts range in the beams from first to last, in degrees.
void see(sensor_msgs::msg::LaserScan & scan, int first, int last, float range)
{
  std::fill(scan.ranges.begin() + 90 + first, scan.ranges.begin() + 91 + last, range);
}

}  // namespace

TEST(IsWayClear, AClosedDoorIsNot)
{
  EXPECT_FALSE(justina_bt_nodes::isWayClear(closedDoor(), 1.2));
}

TEST(IsWayClear, AnOpenDoorIsEvenIfTheWallIsNear)
{
  auto scan = closedDoor();
  see(scan, -25, 25, 3.0F);
  EXPECT_TRUE(justina_bt_nodes::isWayClear(scan, 1.2));
  see(scan, -25, 25, std::numeric_limits<float>::infinity());
  EXPECT_TRUE(justina_bt_nodes::isWayClear(scan, 1.2));
}

TEST(IsWayClear, AHalfOpenDoorIsNot)
{
  auto scan = closedDoor();
  see(scan, 3, 25, 3.0F);
  EXPECT_FALSE(justina_bt_nodes::isWayClear(scan, 1.2));
}

TEST(IsWayClear, ErrorsOfTheLaserDoNotCount)
{
  auto scan = closedDoor();
  see(scan, -8, 10, std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(justina_bt_nodes::isWayClear(scan, 1.2));
  see(scan, -90, 90, 0.0F);
  EXPECT_FALSE(justina_bt_nodes::isWayClear(scan, 1.2));
}

TEST(WaitForDoor, WaitsUntilItIsOpen)
{
  rclcpp::init(0, nullptr);
  const auto node = std::make_shared<rclcpp::Node>("executive");
  const auto laser =
    node->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS{});
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<justina_bt_nodes::WaitForDoor>(
    "WaitForDoor", BT::RosNodeParams{node, "scan"});
  const auto tree = [&factory](const std::string & ports) {
      return factory.createTreeFromText(
        "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><WaitForDoor " + ports +
        "/></BehaviorTree></root>");
    };
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  // Ticks at 100 Hz, with a scan each time, until it ends or a second passes.
  const auto run = [&](BT::Tree & waiting, const sensor_msgs::msg::LaserScan & scan) {
      auto status = waiting.tickOnce();
      for (int i = 0; i < 100 && status == BT::NodeStatus::RUNNING; ++i) {
        laser->publish(scan);
        rclcpp::sleep_for(std::chrono::milliseconds{10});
        executor.spin_some();
        status = waiting.tickOnce();
      }
      return status;
    };
  auto open = closedDoor();
  see(open, -25, 25, 3.0F);

  auto patient = tree("");
  EXPECT_EQ(run(patient, closedDoor()), BT::NodeStatus::RUNNING);
  EXPECT_EQ(run(patient, open), BT::NodeStatus::SUCCESS);
  auto hurried = tree("timeout_s=\"0.3\"");
  EXPECT_EQ(run(hurried, closedDoor()), BT::NodeStatus::FAILURE);
  rclcpp::shutdown();
}
