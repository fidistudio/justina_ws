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

#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "justina_gazebo/velocity_limits.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace justina_gazebo
{

using geometry_msgs::msg::Twist;

/// Sits between cmd_vel and the simulated base: limits velocities like the real
/// driver does and stops the robot when commands stop arriving.
///
/// Time is read from the node clock, so with use_sim_time the timeout is measured
/// in simulated seconds and nothing is published while the simulation is paused.
class CmdVelWatchdog : public rclcpp::Node
{
public:
  explicit CmdVelWatchdog(const rclcpp::NodeOptions & options)
  : Node("cmd_vel_watchdog", options),
    linear_{declare_parameter("min_linear_vel", 0.02), declare_parameter("max_linear_vel", 3.0)},
    angular_{declare_parameter("min_angular_vel", 0.07), declare_parameter("max_angular_vel", 3.0)},
    timeout_{rclcpp::Duration::from_seconds(declare_parameter("timeout", 0.5))}
  {
    validate("linear", linear_);
    validate("angular", angular_);
    if (timeout_ <= rclcpp::Duration::from_seconds(0.0)) {
      throw std::invalid_argument("timeout must be positive");
    }

    publisher_ = create_publisher<Twist>("cmd_vel_out", 10);
    subscription_ = create_subscription<Twist>(
      "cmd_vel_in", 10, [this](const Twist & command) {store(command);});
    timer_ = create_timer(std::chrono::milliseconds{50}, [this]() {publish();});
  }

private:
  static void validate(const std::string & axis, const VelocityLimits & limits)
  {
    if (limits.min < 0.0 || limits.min > limits.max) {
      throw std::invalid_argument(
              axis + " limits must satisfy 0 <= min_" + axis + "_vel <= max_" + axis + "_vel");
    }
  }

  void store(const Twist & command)
  {
    Twist limited;
    limited.linear.x = linear_.apply(command.linear.x);
    limited.linear.y = linear_.apply(command.linear.y);
    limited.angular.z = angular_.apply(command.angular.z);
    command_ = limited;
    received_at_ = now();
  }

  void publish()
  {
    const bool expired = command_ && now() - received_at_ > timeout_;
    if (expired) {
      command_.reset();
    }
    publisher_->publish(command_.value_or(Twist{}));
  }

  VelocityLimits linear_;
  VelocityLimits angular_;
  rclcpp::Duration timeout_;
  std::optional<Twist> command_;
  rclcpp::Time received_at_;
  rclcpp::Publisher<Twist>::SharedPtr publisher_;
  rclcpp::Subscription<Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace justina_gazebo

RCLCPP_COMPONENTS_REGISTER_NODE(justina_gazebo::CmdVelWatchdog)
