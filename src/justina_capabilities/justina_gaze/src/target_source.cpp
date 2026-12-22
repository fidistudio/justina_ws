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

#include "justina_gaze/target_source.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace justina_gaze
{

namespace
{

using geometry_msgs::msg::Point;
using geometry_msgs::msg::PointStamped;

// Slower than this, the base stands still: its velocity is only noise.
constexpr double kMinSpeed{0.05};

[[nodiscard]] double distance(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

/// The point at the given distance from from, towards to (or past it).
[[nodiscard]] Point advance(const Point & from, const Point & to, double length)
{
  const double fraction = length / distance(from, to);
  Point point;
  point.x = std::lerp(from.x, to.x, fraction);
  point.y = std::lerp(from.y, to.y, fraction);
  point.z = std::lerp(from.z, to.z, fraction);
  return point;
}

}  // namespace

FixedTarget::FixedTarget(const PanTilt & angles)
: m_angles{angles}
{
}

TargetUpdate FixedTarget::update(const rclcpp::Time & /*now*/, bool isOnTarget)
{
  return {isOnTarget ? TargetStatus::Reached : TargetStatus::Looking, m_angles};
}

PointTarget::PointTarget(
  const tf2_ros::Buffer & tf, PointStamped point, std::string fixedFrame,
  const rclcpp::Time & start, const rclcpp::Duration & timeout)
: m_tf{tf},
  m_point{std::move(point)},
  m_fixedFrame{std::move(fixedFrame)},
  m_deadline{start + timeout}
{
}

TargetUpdate PointTarget::update(const rclcpp::Time & now, bool isOnTarget)
{
  if (!m_isFixed) {
    try {
      m_point = m_tf.transform(m_point, m_fixedFrame);
      m_isFixed = true;
    } catch (const tf2::TransformException &) {
      return {now < m_deadline ? TargetStatus::Looking : TargetStatus::Lost, std::nullopt};
    }
  }
  return {isOnTarget ? TargetStatus::Reached : TargetStatus::Looking, m_point};
}

PersonTarget::PersonTarget(
  const Observations & observations, std::string personId, const rclcpp::Time & start,
  const rclcpp::Duration & timeout)
: m_observations{observations},
  m_personId{std::move(personId)},
  m_lastSeen{start},
  m_timeout{timeout}
{
}

TargetUpdate PersonTarget::update(const rclcpp::Time & now, bool /*isOnTarget*/)
{
  if (m_observations.people) {
    const auto & people = *m_observations.people;
    const rclcpp::Time stamp{people.header.stamp, now.get_clock_type()};
    const auto person = std::ranges::find_if(
      people.people, [this](const auto & candidate) {
        return candidate.person_id == m_personId ||
               std::to_string(candidate.track_id) == m_personId;
      });
    if (person != people.people.end() && now - stamp < m_timeout) {
      PointStamped head;
      head.header.frame_id = person->pose.header.frame_id;
      head.point = person->head;
      m_lastHead = head;
      m_lastSeen = std::max(m_lastSeen, stamp);
    }
  }
  const bool isLost = now - m_lastSeen >= m_timeout;
  return {isLost ? TargetStatus::Lost : TargetStatus::Looking, m_lastHead};
}

NavGoalTarget::NavGoalTarget(const Observations & observations)
: m_observations{observations}
{
}

TargetUpdate NavGoalTarget::update(const rclcpp::Time & /*now*/, bool /*isOnTarget*/)
{
  const auto & plan = m_observations.plan;
  if (!plan || plan->poses.empty()) {
    return {};
  }
  PointStamped goal;
  goal.header.frame_id = plan->header.frame_id;
  goal.point = plan->poses.back().pose.position;
  return {TargetStatus::Looking, goal};
}

std::optional<Point> pointAlongPath(
  const nav_msgs::msg::Path & path, const Point & position, double lookahead)
{
  const auto & poses = path.poses;
  const auto closest = std::ranges::min_element(
    poses, {}, [&position](const auto & pose) {return distance(pose.pose.position, position);});
  if (closest == poses.end() || distance(closest->pose.position, position) > lookahead) {
    return std::nullopt;
  }

  double remaining = lookahead;
  for (auto pose = closest; std::next(pose) != poses.end(); ++pose) {
    const auto & from = pose->pose.position;
    const auto & to = std::next(pose)->pose.position;
    const double length = distance(from, to);
    if (length >= remaining && length > 0.0) {
      return advance(from, to, remaining);
    }
    remaining -= length;
  }

  // The path ends before: go on in the direction it arrives. The last pose may
  // repeat the one before it, so the direction comes from one that does not.
  const auto & end = poses.back().pose.position;
  const auto before = std::find_if(
    poses.rbegin(), poses.rend(), [&end](const auto & pose) {
      return distance(pose.pose.position, end) > 0.1;
    });
  if (before == poses.rend()) {
    return std::nullopt;
  }
  const auto & from = before->pose.position;
  return advance(from, end, distance(from, end) + remaining);
}

PathTarget::PathTarget(
  const Observations & observations, const tf2_ros::Buffer & tf, std::string baseFrame,
  double lookahead)
: m_observations{observations},
  m_tf{tf},
  m_baseFrame{std::move(baseFrame)},
  m_lookahead{lookahead}
{
}

TargetUpdate PathTarget::update(const rclcpp::Time & /*now*/, bool /*isOnTarget*/)
{
  const auto onPlan = pointOnPlan();
  return {TargetStatus::Looking, onPlan ? *onPlan : pointAlongMotion()};
}

std::optional<PointStamped> PathTarget::pointOnPlan() const
{
  if (!m_observations.plan) {
    return std::nullopt;
  }
  const auto & plan = *m_observations.plan;
  Point position;
  try {
    const auto base = m_tf.lookupTransform(plan.header.frame_id, m_baseFrame, tf2::TimePointZero);
    position.x = base.transform.translation.x;
    position.y = base.transform.translation.y;
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
  const auto point = pointAlongPath(plan, position, m_lookahead);
  if (!point) {
    return std::nullopt;
  }
  PointStamped ahead;
  ahead.header.frame_id = plan.header.frame_id;
  ahead.point = *point;
  return ahead;
}

PointStamped PathTarget::pointAlongMotion() const
{
  PointStamped ahead;
  ahead.header.frame_id = m_baseFrame;
  ahead.point.x = m_lookahead;
  if (m_observations.odometry) {
    const auto & velocity = m_observations.odometry->twist.twist.linear;
    const double speed = std::hypot(velocity.x, velocity.y);
    if (speed > kMinSpeed) {
      ahead.point.x = m_lookahead * velocity.x / speed;
      ahead.point.y = m_lookahead * velocity.y / speed;
    }
  }
  return ahead;
}

ScanTarget::ScanTarget(const HeadLimits & limits, double tilt)
: m_ends{{{limits.lower.pan, tilt}, {limits.upper.pan, tilt}}}
{
}

TargetUpdate ScanTarget::update(const rclcpp::Time & /*now*/, bool isOnTarget)
{
  if (isOnTarget) {
    if (m_next + 1 == m_ends.size()) {
      return {TargetStatus::Reached, m_ends.back()};
    }
    ++m_next;
  }
  return {TargetStatus::Looking, m_ends[m_next]};
}

GuideTarget::GuideTarget(
  PathTarget path, PersonTarget person, const rclcpp::Time & start,
  const rclcpp::Duration & period, const rclcpp::Duration & duration)
: m_path{std::move(path)},
  m_person{std::move(person)},
  m_period{period},
  m_duration{duration},
  m_phaseStart{start}
{
}

TargetUpdate GuideTarget::update(const rclcpp::Time & now, bool isOnTarget)
{
  const auto person = m_person.update(now, isOnTarget);
  const bool isVisible = person.status == TargetStatus::Looking && person.target;

  if (m_isGlancing && (!isVisible || isGlanceOver(now, isOnTarget))) {
    m_isGlancing = false;
    m_phaseStart = now;
  } else if (!m_isGlancing && isVisible && now - m_phaseStart >= m_period) {
    m_isGlancing = true;
    m_phaseStart = now;
    m_personSeen.reset();
  }
  return m_isGlancing ? person : m_path.update(now, isOnTarget);
}

bool GuideTarget::isGlanceOver(const rclcpp::Time & now, bool isOnTarget)
{
  if (isOnTarget && !m_personSeen) {
    m_personSeen = now;
  }
  // The period also bounds a glance at somebody the head cannot catch up with.
  return (m_personSeen && now - *m_personSeen >= m_duration) || now - m_phaseStart >= m_period;
}

}  // namespace justina_gaze
