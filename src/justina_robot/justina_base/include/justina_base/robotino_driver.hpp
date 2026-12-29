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

#ifndef JUSTINA_BASE__ROBOTINO_DRIVER_HPP_
#define JUSTINA_BASE__ROBOTINO_DRIVER_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "justina_base/base_connection.hpp"
#include "justina_base/velocity_command.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace justina_base
{

/// Serves the part of the hardware contract that belongs to the base: obeys
/// cmd_vel and publishes odom, its transform and emergency_stop.
///
/// It is also the brake. It repeats the velocity to the base all the time, and
/// that velocity is zero when commands stop arriving, when the stop button or
/// the bumper is pressed, and while the base has not told how the button is.
/// It runs next to the motors, so losing the main computer stops the robot.
///
/// Configured, it connects to the base; only active it obeys and publishes.
/// If the base is off or the link breaks, it keeps trying to connect.
class RobotinoDriver : public rclcpp_lifecycle::LifecycleNode
{
public:
  RobotinoDriver(std::unique_ptr<BaseConnection> base, const rclcpp::NodeOptions & options);
  ~RobotinoDriver() override;

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  using Bool = std_msgs::msg::Bool;
  using Odometry = nav_msgs::msg::Odometry;
  using TwistStamped = geometry_msgs::msg::TwistStamped;

  // The manual of the API asks for a velocity about every 100 ms.
  static constexpr std::chrono::milliseconds kPeriod{20};

  [[nodiscard]] VelocityLimits limits(std::string_view axis) const;
  void storeCommand(const TwistStamped & command);
  void update();
  [[nodiscard]] bool isStopPressed(const BaseReadings & readings);
  void publishOdometry(const BaseOdometry & odometry);
  void halt();

  std::unique_ptr<BaseConnection> m_base;
  std::optional<VelocityCommand> m_command;
  std::int64_t m_stopInput{0};
  bool m_stopPressedValue{false};
  bool m_usesBumper{true};

  std::unique_ptr<tf2_ros::TransformBroadcaster> m_transformBroadcaster;
  rclcpp_lifecycle::LifecyclePublisher<Odometry>::SharedPtr m_odometryPublisher;
  rclcpp_lifecycle::LifecyclePublisher<Bool>::SharedPtr m_stopPublisher;
  rclcpp::Subscription<TwistStamped>::SharedPtr m_commandSubscription;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_base

#endif  // JUSTINA_BASE__ROBOTINO_DRIVER_HPP_
