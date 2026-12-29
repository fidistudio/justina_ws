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

#include "justina_base/robotino_driver.hpp"

#include <format>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace justina_base
{

namespace
{

constexpr auto kOdometryFrame{"odom"};
constexpr auto kBaseFrame{"base_footprint"};
constexpr int kWarningPeriodMs{2000};

/// For the brake: unlike the system clock, which chrony may move back, it
/// never makes an old command look new.
VelocityCommand::Time steadyNow()
{
  return std::chrono::steady_clock::now().time_since_epoch();
}

}  // namespace

RobotinoDriver::RobotinoDriver(
  std::unique_ptr<BaseConnection> base, const rclcpp::NodeOptions & options)
: LifecycleNode{"robotino_driver", options}, m_base{std::move(base)}
{
  // The meaning of each one is in config/robotino_driver.yaml.
  declare_parameter("address", "172.27.1.1");
  declare_parameter("min_linear_vel", 0.02);
  declare_parameter("max_linear_vel", 0.5);
  declare_parameter("min_angular_vel", 0.07);
  declare_parameter("max_angular_vel", 1.0);
  declare_parameter("timeout", 0.5);
  declare_parameter("stop_input", 6);
  declare_parameter("stop_pressed_value", false);
  declare_parameter("use_bumper", true);
}

RobotinoDriver::~RobotinoDriver()
{
  halt();
}

VelocityLimits RobotinoDriver::limits(std::string_view axis) const
{
  return VelocityLimits{
    get_parameter(std::format("min_{}_vel", axis)).as_double(),
    get_parameter(std::format("max_{}_vel", axis)).as_double()};
}

RobotinoDriver::CallbackReturn RobotinoDriver::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  m_stopInput = get_parameter("stop_input").as_int();
  m_stopPressedValue = get_parameter("stop_pressed_value").as_bool();
  m_usesBumper = get_parameter("use_bumper").as_bool();
  if (m_stopInput < 0) {
    RCLCPP_ERROR(get_logger(), "stop_input must not be negative");
    return CallbackReturn::FAILURE;
  }

  try {
    const std::chrono::duration<double> timeout{get_parameter("timeout").as_double()};
    m_command.emplace(
      limits("linear"), limits("angular"),
      std::chrono::duration_cast<VelocityCommand::Time>(timeout));
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Invalid parameters: %s", error.what());
    return CallbackReturn::FAILURE;
  }

  m_transformBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  m_odometryPublisher = create_publisher<Odometry>("odom", rclcpp::SystemDefaultsQoS{});
  m_stopPublisher = create_publisher<Bool>("emergency_stop", rclcpp::QoS{1}.transient_local());

  const auto address = get_parameter("address").as_string();
  RCLCPP_INFO(get_logger(), "Connecting to the base at %s", address.c_str());
  m_base->connect(address);
  return CallbackReturn::SUCCESS;
}

RobotinoDriver::CallbackReturn RobotinoDriver::on_activate(const rclcpp_lifecycle::State & state)
{
  m_commandSubscription = create_subscription<TwistStamped>(
    "cmd_vel", rclcpp::SystemDefaultsQoS{},
    [this](const TwistStamped & command) {storeCommand(command);});
  m_timer = create_wall_timer(kPeriod, [this] {update();});
  return LifecycleNode::on_activate(state);
}

RobotinoDriver::CallbackReturn RobotinoDriver::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  halt();
  return LifecycleNode::on_deactivate(state);
}

RobotinoDriver::CallbackReturn RobotinoDriver::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  m_base->disconnect();
  m_stopPublisher.reset();
  m_odometryPublisher.reset();
  m_transformBroadcaster.reset();
  m_command.reset();
  return CallbackReturn::SUCCESS;
}

RobotinoDriver::CallbackReturn RobotinoDriver::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  halt();
  m_base->disconnect();
  return CallbackReturn::SUCCESS;
}

void RobotinoDriver::halt()
{
  m_timer.reset();
  m_commandSubscription.reset();
  if (m_command) {
    m_command->clear();
    m_base->write({});
  }
}

void RobotinoDriver::storeCommand(const TwistStamped & command)
{
  const rclcpp::Time stamp{command.header.stamp, get_clock()->get_clock_type()};
  // A zero stamp means the sender did not fill it in; judge it on arrival only.
  if (stamp.nanoseconds() != 0 &&
    m_command->isTooOld((now() - stamp).to_chrono<VelocityCommand::Time>()))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriodMs,
      "Dropping an old command: is the clock of the main computer behind?");
    return;
  }
  m_command->store(
    {command.twist.linear.x, command.twist.linear.y, command.twist.angular.z}, steadyNow());
}

void RobotinoDriver::update()
{
  const auto readings = m_base->read();
  if (!m_base->isConnected()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriodMs, "Not connected to the base; trying");
    m_command->clear();
    return;
  }

  const bool isPressed = isStopPressed(readings);
  // Forgotten, not only ignored: on release the base waits for a new command.
  if (isPressed || (m_usesBumper && readings.hasContact)) {
    m_command->clear();
  }
  m_base->write(m_command->at(steadyNow()));

  Bool stop;
  stop.data = isPressed;
  m_stopPublisher->publish(stop);
  if (readings.odometry) {
    publishOdometry(*readings.odometry);
  }
}

bool RobotinoDriver::isStopPressed(const BaseReadings & readings)
{
  const auto input = static_cast<std::size_t>(m_stopInput);
  if (input >= readings.digitalInputs.size()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriodMs,
      "The base has not told how digital input %zu is: taking the stop button as pressed", input);
    return true;
  }
  return readings.digitalInputs[input] == m_stopPressedValue;
}

void RobotinoDriver::publishOdometry(const BaseOdometry & odometry)
{
  Odometry message;
  message.header.stamp = now();
  message.header.frame_id = kOdometryFrame;
  message.child_frame_id = kBaseFrame;
  message.pose.pose.position.x = odometry.x;
  message.pose.pose.position.y = odometry.y;
  message.pose.pose.orientation.z = std::sin(odometry.yaw / 2.0);
  message.pose.pose.orientation.w = std::cos(odometry.yaw / 2.0);
  message.twist.twist.linear.x = odometry.velocity.x;
  message.twist.twist.linear.y = odometry.velocity.y;
  message.twist.twist.angular.z = odometry.velocity.yaw;
  m_odometryPublisher->publish(message);

  geometry_msgs::msg::TransformStamped transform;
  transform.header = message.header;
  transform.child_frame_id = kBaseFrame;
  transform.transform.translation.x = odometry.x;
  transform.transform.translation.y = odometry.y;
  transform.transform.rotation = message.pose.pose.orientation;
  m_transformBroadcaster->sendTransform(transform);
}

}  // namespace justina_base
