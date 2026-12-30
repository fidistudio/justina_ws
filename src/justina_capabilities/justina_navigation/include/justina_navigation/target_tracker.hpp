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

#ifndef JUSTINA_NAVIGATION__TARGET_TRACKER_HPP_
#define JUSTINA_NAVIGATION__TARGET_TRACKER_HPP_

#include <cstdint>
#include <deque>
#include <optional>
#include <set>
#include <string>

#include "justina_interfaces/msg/person.hpp"
#include "justina_interfaces/msg/person_array.hpp"
#include "rclcpp/time.hpp"

namespace justina_navigation
{

/// A place on the floor, in the map.
struct Position
{
  double x{0.0};
  double y{0.0};
};

[[nodiscard]] double distance(const Position & a, const Position & b);

/// Where a person walked, the oldest place first.
using Trail = std::deque<Position>;

/// Knows which of the people that PerceivePeople sees is the one to follow, and
/// remembers the way that person walked.
///
/// A person who goes out of sight comes back with another number. Then it is the
/// one who appears closest to the last place, no farther than somebody can have
/// walked since then nor than reacquireRadius.
/// Somebody who was in view together with the person is never taken for them.
class TargetTracker
{
public:
  /// personId is a name of the knowledge base or a track number; empty is the
  /// closest person.
  TargetTracker(std::string personId, double reacquireRadius);

  /// Looks for the person among the people of one image; false if not there.
  bool update(const justina_interfaces::msg::PersonArray & people);

  [[nodiscard]] bool hasTarget() const {return !m_trail.empty();}
  /// Name or track number, as Gaze takes it; it may change after losing sight.
  [[nodiscard]] const std::string & personId() const {return m_personId;}
  /// Empty until the person is seen; the last one is where the person is.
  [[nodiscard]] const Trail & trail() const {return m_trail;}

private:
  using Person = justina_interfaces::msg::Person;
  using People = justina_interfaces::msg::PersonArray::_people_type;

  [[nodiscard]] People::const_iterator find(const People & people, double radius) const;
  void remember(const Position & position);

  std::string m_personId;
  double m_reacquireRadius;
  rclcpp::Time m_lastSeen;
  std::optional<std::uint32_t> m_trackId;
  std::set<std::uint32_t> m_others;  // seen together with the person
  Trail m_trail;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__TARGET_TRACKER_HPP_
