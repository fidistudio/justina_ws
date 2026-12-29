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

#include "justina_navigation/follow_goal.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace justina_navigation
{

namespace
{

constexpr double kDirectionLength{0.5};  // m of the trail that tell where the person was going

[[nodiscard]] double directionTo(const Position & from, const Position & to)
{
  return std::atan2(to.y - from.y, to.x - from.x);
}

}  // namespace

Trail::const_reverse_iterator placeBefore(const Trail & trail, double length)
{
  return std::find_if(
    trail.rbegin(), trail.rend(), [&](const Position & place) {
      return distance(place, trail.back()) >= length;
    });
}

FollowGoal goalBehind(const Trail & trail, const Position & robot, double followDistance)
{
  const auto & person = trail.back();
  const double toPerson = distance(robot, person);
  if (toPerson <= followDistance) {
    return {robot, directionTo(robot, person)};
  }
  const auto behind = placeBefore(trail, followDistance);
  if (behind != trail.rend() && distance(robot, *behind) < toPerson) {
    return {*behind, directionTo(*behind, person)};
  }
  const double fraction = followDistance / toPerson;
  return {
    {std::lerp(person.x, robot.x, fraction), std::lerp(person.y, robot.y, fraction)},
    directionTo(robot, person)};
}

FollowGoal goalAtTheEnd(const Trail & trail, const Position & robot)
{
  const auto & last = trail.back();
  const auto before = placeBefore(trail, kDirectionLength);
  return {last, directionTo(before == trail.rend() ? robot : *before, last)};
}

bool isFar(const FollowGoal & a, const FollowGoal & b, double minDistance, double minAngle)
{
  const double turn = std::remainder(b.yaw - a.yaw, 2.0 * std::numbers::pi);
  return distance(a.position, b.position) > minDistance || std::abs(turn) > minAngle;
}

}  // namespace justina_navigation
