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

#ifndef JUSTINA_GAZE__HEAD_COMMANDER_HPP_
#define JUSTINA_GAZE__HEAD_COMMANDER_HPP_

#include <optional>
#include <string>

#include "justina_gaze/head_geometry.hpp"
#include "justina_gaze/target_source.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/buffer.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace justina_gaze
{

struct HeadConfig
{
  std::string panJoint;
  std::string tiltJoint;
  std::string neckFrame;    // does not move with the head; x to the front, z up
  std::string tiltFrame;    // its origin is on the pan and tilt axes
  std::string cameraFrame;  // x along the optical axis
  HeadLimits limits;
  double maxVelocity{0.0};  // rad/s
  double tolerance{0.0};    // rad; closer than this, the head is on target
  double minDuration{0.0};  // s; shortest trajectory, no less than a control cycle
};

/// Turns targets into trajectories of the head controller, the only place
/// that commands the head.
class HeadCommander
{
public:
  HeadCommander(
    rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, HeadConfig config);

  /// Moves the head towards target, within the limits and the velocity. Call
  /// it on every cycle; it commands only when something changed.
  void aim(const HeadTarget & target, const rclcpp::Time & now);

  /// Stops the head where it is.
  void stop();

  /// Forgets the previous target, so isOnTarget() is false until the next aim().
  void reset(const rclcpp::Time & now);

  /// Whether the head looks at the last target, or as close as its limits let it.
  [[nodiscard]] bool isOnTarget() const;
  /// Whether the last target was beyond the limits.
  [[nodiscard]] bool isClipped() const noexcept;
  /// Time since the head last moved or was on target.
  [[nodiscard]] rclcpp::Duration timeStuck(const rclcpp::Time & now);
  /// Where the joints are; std::nullopt until /joint_states arrives.
  [[nodiscard]] std::optional<PanTilt> position() const noexcept;
  /// Whether a head controller listens to the commands.
  [[nodiscard]] bool isControllerReady() const;

private:
  using JointState = sensor_msgs::msg::JointState;
  using JointTrajectory = trajectory_msgs::msg::JointTrajectory;

  void storePosition(const JointState & jointState);
  [[nodiscard]] std::optional<PanTilt> toAngles(const HeadTarget & target) const;
  void send(const PanTilt & angles, double seconds);

  const tf2_ros::Buffer & m_tf;
  HeadConfig m_config;
  rclcpp::Logger m_logger;
  rclcpp::Clock::SharedPtr m_clock;
  rclcpp_lifecycle::LifecyclePublisher<JointTrajectory>::SharedPtr m_publisher;
  rclcpp::Subscription<JointState>::SharedPtr m_subscription;

  std::optional<PanTilt> m_position;
  std::optional<PanTilt> m_desired;   // last target, within the limits
  std::optional<PanTilt> m_sent;      // last command
  rclcpp::Time m_arrival;             // when the last command should be done
  bool m_isClipped{false};
  std::optional<PanTilt> m_lastMoved;  // position when the head last moved
  rclcpp::Time m_lastMovedTime{m_arrival};
};

}  // namespace justina_gaze

#endif  // JUSTINA_GAZE__HEAD_COMMANDER_HPP_
