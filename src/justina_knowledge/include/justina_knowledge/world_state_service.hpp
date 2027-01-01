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

#include <chrono>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "justina_knowledge/arena.hpp"

namespace justina_knowledge
{

/// What the services ask for. Drinks are the objects of the category "drinks"
/// and the drink names of the arena, so Listen can ask for them alone. Guests
/// are the persons and many more names: too many to help Listen with an order.
enum class Kind { Rooms, Locations, Persons, Guests, Objects, Drinks };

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
  std::vector<std::string> shelfIds;  // of a cabinet, in the order of the arena
  std::string locationClass;
};

/// Where an object goes when she tidies up.
struct Destination
{
  Resolution place;
  std::string withinReachId;  // place or, if the arm does not reach it, another shelf; maybe none
  std::string similarName;  // category of what is already on that shelf; empty if none
};

/// Who has an object: only one of them at a time.
enum class Ownership { Unknown, AtLocation, HeldByPerson, HeldByRobot };

/// Where an object was last seen.
struct ObjectSighting
{
  std::string typeId;
  Ownership ownership{Ownership::Unknown};
  std::string ownerId;  // location, person or arm, depending on ownership
  std::chrono::nanoseconds stamp{};
};

enum class UpdateResult { Ok, UnknownObject, UnknownLocation };

/// Facade over the knowledge base: the questions the rest of the robot asks.
/// Plain C++, so it is tested without ROS. It holds the arena layer, read once
/// at configure, and where the objects were seen, only in memory.
class WorldStateService
{
public:
  explicit WorldStateService(Arena arena);

  [[nodiscard]] const std::string & frameId() const noexcept;

  /// Finds the entity whose id, display name or alias matches spoken once
  /// both are normalized. Fuzzy matching is Listen's job, not this one.
  [[nodiscard]] std::optional<Resolution> resolve(Kind kind, std::string_view spoken) const;

  /// Every entity of a kind with its aliases, for Listen and Interpret. The shelves of a
  /// cabinet are left out: an order names the cabinet.
  [[nodiscard]] std::vector<Entity> vocabulary(Kind kind) const;

  /// Where to look for an object or a category of objects, best place first:
  /// where it was last seen, and then where it usually is. With a room, only in it and its
  /// parts, and then on the rest of its furniture with a surface. needsSurface leaves out the
  /// places without one, and the shelves, where the arm does not reach yet.
  /// std::nullopt if a name is unknown.
  [[nodiscard]] std::optional<std::vector<std::string>> searchPlan(
    std::string_view objectOrCategory, std::string_view room, bool needsSurface = false) const;

  /// Records where an object is now, instead of where it was. Ownership::Unknown
  /// says that the object, or no object of the category, is at the location
  /// ownerId: it forgets those last seen there, and only those.
  [[nodiscard]] UpdateResult updateObject(ObjectSighting sighting);

  /// The objects seen, the last one first. An empty argument does not filter.
  [[nodiscard]] std::vector<ObjectSighting> sightings(
    std::string_view objectOrCategory, std::string_view location) const;

  /// Where an object goes: the place of its category or, if that is a cabinet, the shelf
  /// where most objects of its category were seen; if there are none, the one with fewest objects.
  /// std::nullopt if the object is unknown or if the arena does not say.
  [[nodiscard]] std::optional<Destination> destinationOf(std::string_view object) const;

  /// Which of those objects is the "biggest", "smallest", "thinnest", "heaviest" or
  /// "lightest" by the sizes and weights of the arena. The objects without them do not
  /// count; std::nullopt if none has them or the comparison is another one.
  [[nodiscard]] std::optional<Resolution> compareObjects(
    const std::vector<std::string> & typeIds, std::string_view comparison) const;

  /// Forgets where every object was seen.
  void forgetObjects() noexcept;

private:
  /// The id of an object, or those of a category; none if the name is unknown.
  [[nodiscard]] std::vector<std::string> typeIds(std::string_view objectOrCategory) const;

  /// The shelves of a cabinet, in the order of the arena; none if it is not one.
  [[nodiscard]] std::vector<const Location *> shelvesOf(std::string_view cabinetId) const;

  Arena m_arena;
  std::vector<ObjectSighting> m_sightings;  // one per object at most, the last one at the end
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__WORLD_STATE_SERVICE_HPP_
