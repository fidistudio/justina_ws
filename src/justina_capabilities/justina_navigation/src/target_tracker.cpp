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

#include "justina_navigation/target_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace justina_navigation
{

namespace
{

constexpr double kTrailStep{0.1};  // m between two places of the trail
constexpr double kTrackJump{0.5};  // m that a person seems to move when the track is a new one
constexpr double kWalkingSpeed{1.2};  // m/s
constexpr std::size_t kMaxTrail{100};  // places: the last 10 m

[[nodiscard]] Position positionOf(const justina_interfaces::msg::Person & person)
{
  const auto & position = person.pose.pose.position;
  return {position.x, position.y};
}

}  // namespace

double distance(const Position & a, const Position & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

TargetTracker::TargetTracker(std::string personId, double reacquireRadius)
: m_personId{std::move(personId)},
  m_reacquireRadius{reacquireRadius}
{
}

bool TargetTracker::update(const justina_interfaces::msg::PersonArray & people)
{
  const rclcpp::Time now{people.header.stamp};
  const double radius = hasTarget() ?
    std::min(kTrackJump + kWalkingSpeed * (now - m_lastSeen).seconds(), m_reacquireRadius) : 0.0;
  const auto target = find(people.people, radius);
  if (target == people.people.end()) {
    return false;
  }
  m_lastSeen = now;
  m_trackId = target->track_id;
  m_personId = target->person_id.empty() ? std::to_string(target->track_id) : target->person_id;
  for (const auto & person : people.people) {
    if (person.track_id != target->track_id) {
      m_others.insert(person.track_id);
    }
  }
  remember(positionOf(*target));
  return true;
}

TargetTracker::People::const_iterator TargetTracker::find(
  const People & people, double radius) const
{
  const auto known = std::ranges::find_if(
    people, [this](const Person & person) {
      return m_trackId ? person.track_id == *m_trackId :
             m_personId == person.person_id || m_personId == std::to_string(person.track_id);
    });
  if (known != people.end()) {
    return known;
  }
  if (!hasTarget()) {
    return m_personId.empty() ? people.begin() : people.end();  // the closest one comes first
  }
  const auto distanceToLast = [this](const Person & person) {
      return distance(positionOf(person), m_trail.back());
    };
  auto closest = people.end();
  for (auto person = people.begin(); person != people.end(); ++person) {
    if (!m_others.contains(person->track_id) && distanceToLast(*person) < radius &&
      (closest == people.end() || distanceToLast(*person) < distanceToLast(*closest)))
    {
      closest = person;
    }
  }
  return closest;
}

void TargetTracker::remember(const Position & position)
{
  // The last place is always the newest one, and the others are a step apart.
  if (m_trail.size() > 1 && distance(m_trail[m_trail.size() - 2], position) < kTrailStep) {
    m_trail.back() = position;
    return;
  }
  if (!m_trail.empty()) {
    // Between two images, a fast person walks more than a step.
    const Position last = m_trail.back();
    const int steps = static_cast<int>(distance(last, position) / kTrailStep);
    for (int i = 1; i < steps; ++i) {
      const double fraction = static_cast<double>(i) / steps;
      m_trail.push_back(
        {std::lerp(last.x, position.x, fraction), std::lerp(last.y, position.y, fraction)});
    }
  }
  m_trail.push_back(position);
  while (m_trail.size() > kMaxTrail) {
    m_trail.pop_front();
  }
}

}  // namespace justina_navigation
