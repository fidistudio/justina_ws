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

#ifndef JUSTINA_NAVIGATION__FOLLOW_GOAL_HPP_
#define JUSTINA_NAVIGATION__FOLLOW_GOAL_HPP_

#include "justina_navigation/target_tracker.hpp"

namespace justina_navigation
{

/// Where the robot should go, in the map.
struct FollowGoal
{
  Position position;
  double yaw{0.0};
};

/// The newest place of the trail at least length away from its end; rend() if there is none.
[[nodiscard]] Trail::const_reverse_iterator placeBefore(const Trail & trail, double length);

/// Behind the person, facing them, followDistance away.
///
/// Behind is on the way that the person walked: it goes around the corners and
/// through the doors, and a person has just been there, so it is free. If the
/// person comes towards the robot, that place is on the other side of them; then
/// it is in between. A robot that is close enough only turns. trail must not be
/// empty.
[[nodiscard]] FollowGoal goalBehind(
  const Trail & trail, const Position & robot, double followDistance);

/// The last place where the person was, facing where they were going: from there
/// the robot sees what is around the corner. trail must not be empty.
[[nodiscard]] FollowGoal goalAtTheEnd(const Trail & trail, const Position & robot);

/// Whether b is so different from a that the robot should go to b instead.
[[nodiscard]] bool isFar(
  const FollowGoal & a, const FollowGoal & b, double minDistance, double minAngle);

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__FOLLOW_GOAL_HPP_
