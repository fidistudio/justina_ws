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

#ifndef JUSTINA_NAVIGATION__BASE_FOLLOWER_HPP_
#define JUSTINA_NAVIGATION__BASE_FOLLOWER_HPP_

namespace justina_navigation
{

/// A place on the floor: metres and radians.
struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// A speed seen from the robot: x to the front and y to the left.
struct Velocity2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct FollowerLimits
{
  double speed;              // m/s
  double turningSpeed;       // rad/s
  double distanceTolerance;  // m
  double turnTolerance;      // rad
};

/// The metres in a straight line between two poses.
[[nodiscard]] double distanceBetween(const Pose2d & from, const Pose2d & to);

/// The shortest turn from one pose to the other, from -pi to pi.
[[nodiscard]] double turnBetween(const Pose2d & from, const Pose2d & to);

/// Takes an omnidirectional base to a pose in a straight line, turning on the way.
///
/// It only looks at where the base is and where it has to be, so the target may move from
/// one call to the next. It slows down to stop there; velocity_smoother does the start.
class BaseFollower
{
public:
  /// Throws std::invalid_argument unless every limit is positive.
  explicit BaseFollower(const FollowerLimits & limits);

  [[nodiscard]] bool isThere(const Pose2d & robot, const Pose2d & target) const;

  /// Both poses in the same frame.
  [[nodiscard]] Velocity2d velocityTo(const Pose2d & robot, const Pose2d & target) const;

private:
  FollowerLimits m_limits;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__BASE_FOLLOWER_HPP_
