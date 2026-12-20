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

#ifndef JUSTINA_GAZEBO__CMD_VEL_WATCHDOG_HPP_
#define JUSTINA_GAZEBO__CMD_VEL_WATCHDOG_HPP_

#include <chrono>
#include <optional>
#include <string_view>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "justina_gazebo/velocity_limits.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_gazebo
{

/// Stands in for the Robotino driver between /base/cmd_vel and the simulated
/// base: limits velocities like the driver does and stops the robot when
/// commands stop arriving or arrive too old.
///
/// Time is read from the node clock, so with use_sim_time the timeout is
/// measured in simulated seconds and nothing is published while the
/// simulation is paused.
class CmdVelWatchdog : public rclcpp::Node
{
public:
  explicit CmdVelWatchdog(const rclcpp::NodeOptions & options);

private:
  using TwistStamped = geometry_msgs::msg::TwistStamped;

  static constexpr std::chrono::milliseconds kPublishPeriod{50};

  [[nodiscard]] VelocityLimits declareLimits(std::string_view axis, double minimum, double maximum);
  [[nodiscard]] bool isTooOld(const TwistStamped & command) const;
  void storeCommand(const TwistStamped & command);
  void publishCommand();

  VelocityLimits m_linearLimits;
  VelocityLimits m_angularLimits;
  rclcpp::Duration m_timeout;
  std::optional<geometry_msgs::msg::Twist> m_command;
  rclcpp::Time m_receivedAt;
  rclcpp::Publisher<TwistStamped>::SharedPtr m_publisher;
  rclcpp::Subscription<TwistStamped>::SharedPtr m_subscription;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_gazebo

#endif  // JUSTINA_GAZEBO__CMD_VEL_WATCHDOG_HPP_
