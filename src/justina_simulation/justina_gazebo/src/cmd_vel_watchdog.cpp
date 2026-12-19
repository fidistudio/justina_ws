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
#include <memory>
#include <optional>

#include "geometry_msgs/msg/twist.hpp"
#include "justina_gazebo/velocity_limits.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_gazebo
{

using geometry_msgs::msg::Twist;
using namespace std::chrono_literals;

/// Sits between cmd_vel and the simulated base: limits velocities like the real
/// driver does and stops the robot when commands stop arriving.
class CmdVelWatchdog : public rclcpp::Node
{
public:
  CmdVelWatchdog()
  : Node("cmd_vel_watchdog"),
    linear_{declare_parameter("min_linear_vel", 0.02), declare_parameter("max_linear_vel", 3.0)},
    angular_{declare_parameter("min_angular_vel", 0.07), declare_parameter("max_angular_vel", 3.0)},
    timeout_{declare_parameter("timeout", 0.5)}
  {
    publisher_ = create_publisher<Twist>("cmd_vel_out", 10);
    subscription_ = create_subscription<Twist>(
      "cmd_vel_in", 10, [this](const Twist & command) {store(command);});
    timer_ = create_wall_timer(50ms, [this]() {publish();});
  }

private:
  using Clock = std::chrono::steady_clock;

  void store(const Twist & command)
  {
    Twist limited;
    limited.linear.x = linear_.apply(command.linear.x);
    limited.linear.y = linear_.apply(command.linear.y);
    limited.angular.z = angular_.apply(command.angular.z);
    command_ = limited;
    received_at_ = Clock::now();
  }

  void publish()
  {
    const bool expired = command_ && Clock::now() - received_at_ > timeout_;
    if (expired) {
      command_.reset();
    }
    publisher_->publish(command_.value_or(Twist{}));
  }

  VelocityLimits linear_;
  VelocityLimits angular_;
  std::chrono::duration<double> timeout_;
  std::optional<Twist> command_;
  Clock::time_point received_at_;
  rclcpp::Publisher<Twist>::SharedPtr publisher_;
  rclcpp::Subscription<Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace justina_gazebo

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<justina_gazebo::CmdVelWatchdog>());
  rclcpp::shutdown();
  return 0;
}
