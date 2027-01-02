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

#include "justina_navigation/base_follower.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace justina_navigation
{

namespace
{

// How hard it brakes at the end: softly, because the speed takes some 0.2 s to arrive.
constexpr double kBraking{0.1};         // m/s^2
constexpr double kTurningBraking{0.3};  // rad/s^2

/// The highest speed from which it can still stop in that distance.
[[nodiscard]] double speedToStop(double distance, double braking, double maximum)
{
  return std::min(maximum, std::sqrt(2.0 * braking * distance));
}

}  // namespace

double distanceBetween(const Pose2d & from, const Pose2d & to)
{
  return std::hypot(to.x - from.x, to.y - from.y);
}

double turnBetween(const Pose2d & from, const Pose2d & to)
{
  return std::remainder(to.yaw - from.yaw, 2.0 * M_PI);
}

BaseFollower::BaseFollower(const FollowerLimits & limits)
: m_limits{limits}
{
  if (std::min({limits.speed, limits.turningSpeed, limits.distanceTolerance,
      limits.turnTolerance}) <= 0.0)
  {
    throw std::invalid_argument{"the limits to follow a pose must be positive"};
  }
}

bool BaseFollower::isThere(const Pose2d & robot, const Pose2d & target) const
{
  return distanceBetween(robot, target) <= m_limits.distanceTolerance &&
         std::abs(turnBetween(robot, target)) <= m_limits.turnTolerance;
}

Velocity2d BaseFollower::velocityTo(const Pose2d & robot, const Pose2d & target) const
{
  Velocity2d velocity;
  // What is already within half the tolerance stays still: the wheels have a minimum speed
  // and the base would shake around the target.
  const double distance = distanceBetween(robot, target);
  if (distance > 0.5 * m_limits.distanceTolerance) {
    const double speed = speedToStop(distance, kBraking, m_limits.speed);
    const double heading = std::atan2(target.y - robot.y, target.x - robot.x) - robot.yaw;
    velocity.x = speed * std::cos(heading);
    velocity.y = speed * std::sin(heading);
  }
  const double turn = turnBetween(robot, target);
  if (std::abs(turn) > 0.5 * m_limits.turnTolerance) {
    velocity.yaw = std::copysign(
      speedToStop(std::abs(turn), kTurningBraking, m_limits.turningSpeed), turn);
  }
  return velocity;
}

}  // namespace justina_navigation
