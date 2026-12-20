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

#include "justina_gazebo/cmd_vel_watchdog.hpp"

#include <format>
#include <stdexcept>
#include <string>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_gazebo
{

CmdVelWatchdog::CmdVelWatchdog(const rclcpp::NodeOptions & options)
: Node{"cmd_vel_watchdog", options},
  m_linearLimits{declareLimits("linear", 0.02, 3.0)},
  m_angularLimits{declareLimits("angular", 0.07, 3.0)},
  m_timeout{rclcpp::Duration::from_seconds(declare_parameter("timeout", 0.5))}
{
  if (m_timeout <= rclcpp::Duration{0, 0}) {
    throw std::invalid_argument{"timeout must be positive"};
  }

  m_publisher = create_publisher<TwistStamped>("cmd_vel_out", rclcpp::SystemDefaultsQoS{});
  m_subscription = create_subscription<TwistStamped>(
    "cmd_vel_in", rclcpp::SystemDefaultsQoS{},
    [this](const TwistStamped & command) {storeCommand(command);});
  m_timer = create_timer(kPublishPeriod, [this] {publishCommand();});
}

VelocityLimits CmdVelWatchdog::declareLimits(
  std::string_view axis, double minimum, double maximum)
{
  return VelocityLimits{
    declare_parameter(std::format("min_{}_vel", axis), minimum),
    declare_parameter(std::format("max_{}_vel", axis), maximum)};
}

bool CmdVelWatchdog::isTooOld(const TwistStamped & command) const
{
  const rclcpp::Time stamp{command.header.stamp, get_clock()->get_clock_type()};
  // A zero stamp means the sender did not fill it in; judge it on arrival only.
  return stamp.nanoseconds() != 0 && now() - stamp > m_timeout;
}

void CmdVelWatchdog::storeCommand(const TwistStamped & command)
{
  if (isTooOld(command)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "Dropping a command older than the timeout");
    return;
  }

  geometry_msgs::msg::Twist limited;
  limited.linear.x = m_linearLimits.apply(command.twist.linear.x);
  limited.linear.y = m_linearLimits.apply(command.twist.linear.y);
  limited.angular.z = m_angularLimits.apply(command.twist.angular.z);
  m_command = limited;
  m_receivedAt = now();
}

void CmdVelWatchdog::publishCommand()
{
  if (m_command && now() - m_receivedAt > m_timeout) {
    m_command.reset();
  }

  TwistStamped output;
  output.header.stamp = now();
  output.header.frame_id = "base_footprint";
  output.twist = m_command.value_or(geometry_msgs::msg::Twist{});
  m_publisher->publish(output);
}

}  // namespace justina_gazebo

RCLCPP_COMPONENTS_REGISTER_NODE(justina_gazebo::CmdVelWatchdog)
