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

#include <chrono>
#include <memory>

#include "justina_navigation/camera_guard.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using namespace std::chrono_literals;

TEST(CameraGuard, TurnsTheCameraOffAndOnAgainWithTheCloud)
{
  // Stands for the real collision_monitor, of which only the parameter matters.
  const auto monitor = std::make_shared<rclcpp::Node>("collision_monitor");
  monitor->declare_parameter("camera.enabled", true);
  const auto cloud = monitor->create_publisher<sensor_msgs::msg::PointCloud2>(
    "perception/points_filtered", rclcpp::SensorDataQoS{});

  const auto guard = std::make_shared<justina_navigation::CameraGuard>(
    rclcpp::NodeOptions{}.append_parameter_override("cloud_timeout", 2.0));
  guard->configure();
  guard->activate();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  executor.add_node(guard->get_node_base_interface());
  const auto isEnabledAfter = [&](std::chrono::milliseconds duration, bool hasCloud) {
      const auto end = std::chrono::steady_clock::now() + duration;
      while (std::chrono::steady_clock::now() < end) {
        if (hasCloud) {
          cloud->publish(sensor_msgs::msg::PointCloud2{});
        }
        executor.spin_some();
        rclcpp::sleep_for(50ms);
      }
      return monitor->get_parameter("camera.enabled").as_bool();
    };

  EXPECT_TRUE(isEnabledAfter(3500ms, true));
  EXPECT_TRUE(isEnabledAfter(1000ms, false));  // a short cut changes nothing
  EXPECT_FALSE(isEnabledAfter(3500ms, false));
  EXPECT_TRUE(isEnabledAfter(2500ms, true));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
