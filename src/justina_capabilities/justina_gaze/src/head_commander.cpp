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

#include "justina_gaze/head_commander.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <utility>

#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace justina_gaze
{

namespace
{

// Smaller changes than this (rad) are not worth a new command.
constexpr double kMinChange{0.005};
constexpr int kWarnPeriodMs{5000};

[[nodiscard]] std::optional<double> findPosition(
  const sensor_msgs::msg::JointState & jointState, const std::string & name)
{
  const auto joint = std::ranges::find(jointState.name, name);
  const auto index = static_cast<std::size_t>(std::distance(jointState.name.begin(), joint));
  if (joint == jointState.name.end() || index >= jointState.position.size()) {
    return std::nullopt;
  }
  return jointState.position[index];
}

}  // namespace

HeadCommander::HeadCommander(
  rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, HeadConfig config)
: m_tf{tf},
  m_config{std::move(config)},
  m_logger{node.get_logger()},
  m_clock{node.get_clock()},
  m_publisher{node.create_publisher<JointTrajectory>("head_controller/joint_trajectory", 1)},
  m_subscription{node.create_subscription<JointState>(
      "joint_states", rclcpp::SensorDataQoS{}.keep_last(1),
      [this](const JointState & jointState) {storePosition(jointState);})},
  m_arrival{node.now()},
  m_lastMovedTime{node.now()}
{
}

void HeadCommander::aim(const HeadTarget & target, const rclcpp::Time & now)
{
  const auto angles = toAngles(target);
  if (!angles || !m_position) {
    return;
  }
  m_desired = m_config.limits.clamp(*angles);
  m_isClipped = maxDifference(*angles, *m_desired) > m_config.tolerance;

  // A command that did not get there is sent again: somebody else moved the
  // head, or the controller was restarted.
  const bool hasChanged = !m_sent || maxDifference(*m_desired, *m_sent) > kMinChange;
  if (hasChanged || (now >= m_arrival && !isOnTarget())) {
    const double seconds = std::max(
      maxDifference(*m_desired, *m_position) / m_config.maxVelocity, m_config.minDuration);
    send(*m_desired, seconds);
    m_arrival = now + rclcpp::Duration::from_seconds(seconds);
  }
}

void HeadCommander::stop()
{
  if (m_position) {
    send(*m_position, m_config.minDuration);
  }
}

void HeadCommander::reset(const rclcpp::Time & now)
{
  m_desired.reset();
  m_isClipped = false;
  m_lastMovedTime = now;
}

bool HeadCommander::isOnTarget() const
{
  return m_desired && m_position && maxDifference(*m_desired, *m_position) <= m_config.tolerance;
}

bool HeadCommander::isClipped() const noexcept
{
  return m_isClipped;
}

rclcpp::Duration HeadCommander::timeStuck(const rclcpp::Time & now)
{
  const bool hasMoved =
    m_position && (!m_lastMoved || maxDifference(*m_position, *m_lastMoved) > kMinChange);
  if (hasMoved || isOnTarget()) {
    m_lastMoved = m_position;
    m_lastMovedTime = now;
  }
  return now - m_lastMovedTime;
}

std::optional<PanTilt> HeadCommander::position() const noexcept
{
  return m_position;
}

bool HeadCommander::isControllerReady() const
{
  return m_publisher->get_subscription_count() > 0;
}

void HeadCommander::storePosition(const JointState & jointState)
{
  const auto pan = findPosition(jointState, m_config.panJoint);
  const auto tilt = findPosition(jointState, m_config.tiltJoint);
  if (pan && tilt) {
    m_position = PanTilt{.pan = *pan, .tilt = *tilt};
  }
}

std::optional<PanTilt> HeadCommander::toAngles(const HeadTarget & target) const
{
  if (const auto * angles = std::get_if<PanTilt>(&target)) {
    return *angles;
  }
  // The latest transforms, with the real height of the torso in them.
  auto point = std::get<geometry_msgs::msg::PointStamped>(target);
  point.header.stamp = builtin_interfaces::msg::Time{};
  try {
    const auto inNeck = m_tf.transform(point, m_config.neckFrame).point;
    const auto axes = m_tf.lookupTransform(
      m_config.neckFrame, m_config.tiltFrame, tf2::TimePointZero).transform.translation;
    const auto camera = m_tf.lookupTransform(
      m_config.tiltFrame, m_config.cameraFrame, tf2::TimePointZero).transform.translation;
    return lookAt({inNeck.x - axes.x, inNeck.y - axes.y, inNeck.z - axes.z}, camera.z);
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN_THROTTLE(
      m_logger, *m_clock, kWarnPeriodMs, "cannot look at the target: %s", error.what());
    return std::nullopt;
  }
}

void HeadCommander::send(const PanTilt & angles, double seconds)
{
  JointTrajectory trajectory;  // stamp 0: start now
  trajectory.joint_names = {m_config.panJoint, m_config.tiltJoint};
  trajectory.points.resize(1);
  trajectory.points.front().positions = {angles.pan, angles.tilt};
  trajectory.points.front().time_from_start = rclcpp::Duration::from_seconds(seconds);
  m_publisher->publish(trajectory);
  m_sent = angles;
}

}  // namespace justina_gaze
