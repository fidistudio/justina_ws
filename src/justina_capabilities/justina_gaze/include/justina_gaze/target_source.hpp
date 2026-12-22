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

#ifndef JUSTINA_GAZE__TARGET_SOURCE_HPP_
#define JUSTINA_GAZE__TARGET_SOURCE_HPP_

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <variant>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "justina_gaze/head_geometry.hpp"
#include "justina_interfaces/msg/person_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "tf2_ros/buffer.hpp"

namespace justina_gaze
{

/// What to look at: angles of the head, or a point in any frame.
using HeadTarget = std::variant<PanTilt, geometry_msgs::msg::PointStamped>;

/// Latest message of every topic that Gaze reads; null until one arrives.
struct Observations
{
  nav_msgs::msg::Path::ConstSharedPtr plan;
  nav_msgs::msg::Odometry::ConstSharedPtr odometry;
  justina_interfaces::msg::PersonArray::ConstSharedPtr people;
};

enum class TargetStatus
{
  Looking,  // keep going
  Reached,  // the mode is over (never in a continuous mode)
  Lost,
};

struct TargetUpdate
{
  TargetStatus status{TargetStatus::Looking};
  std::optional<HeadTarget> target;  // empty: leave the head as it is
};

/// Strategy that decides what to look at, one per mode of the Gaze action.
/// It never moves the head: GazeServer asks it on every control cycle.
class TargetSource
{
public:
  virtual ~TargetSource() = default;

  /// isOnTarget tells whether the head already looks at the previous target.
  [[nodiscard]] virtual TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) = 0;
};

/// FIXED, and the idle pose.
class FixedTarget : public TargetSource
{
public:
  explicit FixedTarget(const PanTilt & angles);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  PanTilt m_angles;
};

/// LOOK_AT_POINT. Keeps the point in fixedFrame, so a point given in the
/// camera frame does not move away with the head.
class PointTarget : public TargetSource
{
public:
  /// Lost if the point cannot be transformed within timeout.
  PointTarget(
    const tf2_ros::Buffer & tf, geometry_msgs::msg::PointStamped point, std::string fixedFrame,
    const rclcpp::Time & start, const rclcpp::Duration & timeout);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  const tf2_ros::Buffer & m_tf;
  geometry_msgs::msg::PointStamped m_point;
  std::string m_fixedFrame;
  rclcpp::Time m_deadline;
  bool m_isFixed{false};
};

/// TRACK_PERSON. personId is a knowledge base id or a track_id in decimal.
class PersonTarget : public TargetSource
{
public:
  /// Lost once nobody has seen the person for timeout.
  PersonTarget(
    const Observations & observations, std::string personId, const rclcpp::Time & start,
    const rclcpp::Duration & timeout);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  const Observations & m_observations;
  std::string m_personId;
  rclcpp::Time m_lastSeen;
  rclcpp::Duration m_timeout;
  std::optional<HeadTarget> m_lastHead;
};

/// LOOK_AT_NAV_GOAL: the end of the plan of Nav2.
class NavGoalTarget : public TargetSource
{
public:
  explicit NavGoalTarget(const Observations & observations);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  const Observations & m_observations;
};

/// Point of the path lookahead metres after the one closest to position. Past
/// the end it goes on straight. std::nullopt if the path has no direction or
/// passes farther than lookahead from position (it is an old one).
[[nodiscard]] std::optional<geometry_msgs::msg::Point> pointAlongPath(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & position, double lookahead);

/// LOOK_ALONG_PATH: the floor, lookahead metres ahead on the plan of Nav2.
/// Without a plan, ahead in the direction the base moves (it is
/// omnidirectional), or in front of it when it stands still.
class PathTarget : public TargetSource
{
public:
  PathTarget(
    const Observations & observations, const tf2_ros::Buffer & tf, std::string baseFrame,
    double lookahead);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  [[nodiscard]] std::optional<geometry_msgs::msg::PointStamped> pointOnPlan() const;
  [[nodiscard]] geometry_msgs::msg::PointStamped pointAlongMotion() const;

  const Observations & m_observations;
  const tf2_ros::Buffer & m_tf;
  std::string m_baseFrame;
  double m_lookahead;
};

/// SCAN: one sweep, from the lower to the upper pan limit.
class ScanTarget : public TargetSource
{
public:
  ScanTarget(const HeadLimits & limits, double tilt);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  std::array<PanTilt, 2> m_ends;
  std::size_t m_next{0};
};

/// GUIDE: the path, with a glance at the person who follows every period. The
/// glance lasts duration from the moment the head gets there. A person out of
/// sight is skipped: whether to wait for them is up to the Task.
class GuideTarget : public TargetSource
{
public:
  GuideTarget(
    PathTarget path, PersonTarget person, const rclcpp::Time & start,
    const rclcpp::Duration & period, const rclcpp::Duration & duration);
  TargetUpdate update(const rclcpp::Time & now, bool isOnTarget) override;

private:
  [[nodiscard]] bool isGlanceOver(const rclcpp::Time & now, bool isOnTarget);

  PathTarget m_path;
  PersonTarget m_person;
  rclcpp::Duration m_period;
  rclcpp::Duration m_duration;
  bool m_isGlancing{false};
  rclcpp::Time m_phaseStart;                 // of the glance, or of the path between two
  std::optional<rclcpp::Time> m_personSeen;  // when the head got to the person
};

}  // namespace justina_gaze

#endif  // JUSTINA_GAZE__TARGET_SOURCE_HPP_
