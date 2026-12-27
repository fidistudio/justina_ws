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


#ifndef JUSTINA_KNOWLEDGE__WORLD_STATE_SERVICE_HPP_
#define JUSTINA_KNOWLEDGE__WORLD_STATE_SERVICE_HPP_

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "justina_knowledge/arena.hpp"

namespace justina_knowledge
{

/// What the services ask for. Drinks are the objects of the category
/// "drinks", so Listen can ask for them alone.
enum class Kind { Rooms, Locations, Persons, Objects, Drinks };

/// Reads "location" or "locations" (any case); std::nullopt if unknown.
[[nodiscard]] std::optional<Kind> kindFromString(std::string_view text);

/// Lower case, '_' and '-' as spaces, single spaces and no leading "the":
/// "The  Dining_Table" -> "dining table".
[[nodiscard]] std::string normalizeName(std::string_view text);

/// An entity found by name, with where to stand to reach it and its surface
/// (both empty for people and objects).
struct Resolution
{
  std::string entityId;
  std::string displayName;
  std::vector<Pose2D> navPoses;
  std::optional<Point3D> surface;
};

/// Facade over the knowledge base: the questions the rest of the robot asks.
/// Plain C++, so it is tested without ROS. For now it holds only the arena
/// layer, read once at configure.
class WorldStateService
{
public:
  explicit WorldStateService(Arena arena);

  [[nodiscard]] const std::string & frameId() const noexcept;

  /// Finds the entity whose id, display name or alias matches spoken once
  /// both are normalized. Fuzzy matching is Listen's job, not this one.
  [[nodiscard]] std::optional<Resolution> resolve(Kind kind, std::string_view spoken) const;

  /// Every entity of a kind with its aliases, for Listen and Interpret.
  [[nodiscard]] std::vector<Entity> vocabulary(Kind kind) const;

  /// Where to look for an object or a category of objects, best place first,
  /// only in one room unless room is empty. std::nullopt if a name is unknown.
  [[nodiscard]] std::optional<std::vector<std::string>> searchPlan(
    std::string_view objectOrCategory, std::string_view room) const;

private:
  Arena m_arena;
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__WORLD_STATE_SERVICE_HPP_
