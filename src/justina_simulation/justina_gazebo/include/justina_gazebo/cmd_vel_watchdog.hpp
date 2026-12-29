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
#include <string_view>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "justina_base/velocity_command.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_gazebo
{

/// Stands in for the Robotino driver between /base/cmd_vel and the simulated
/// base: with the same VelocityCommand, limits velocities and stops the robot
/// when commands stop arriving or arrive too old.
///
/// Time is read from the node clock, so with use_sim_time the timeout is
/// measured in simulated seconds and nothing is published while the
/// simulation is paused.
class CmdVelWatchdog : public rclcpp::Node
{
public:
  explicit CmdVelWatchdog(const rclcpp::NodeOptions & options);

private:
  using Time = justina_base::VelocityCommand::Time;
  using TwistStamped = geometry_msgs::msg::TwistStamped;

  static constexpr std::chrono::milliseconds kPublishPeriod{50};

  [[nodiscard]] justina_base::VelocityLimits declareLimits(
    std::string_view axis, double minimum, double maximum);
  void storeCommand(const TwistStamped & command);
  void publishCommand();

  justina_base::VelocityCommand m_command;
  rclcpp::Publisher<TwistStamped>::SharedPtr m_publisher;
  rclcpp::Subscription<TwistStamped>::SharedPtr m_subscription;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_gazebo

#endif  // JUSTINA_GAZEBO__CMD_VEL_WATCHDOG_HPP_
