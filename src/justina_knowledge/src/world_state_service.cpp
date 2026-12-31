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


#include "justina_knowledge/world_state_service.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace justina_knowledge
{

namespace
{

constexpr std::string_view kDrinksCategory{"drinks"};
constexpr std::string_view kContainer{"container"};  // a class of the arena

bool matches(const Entity & entity, const std::string & spoken)
{
  if (normalizeName(entity.id) == spoken || normalizeName(entity.displayName) == spoken) {
    return true;
  }
  return std::ranges::any_of(
    entity.aliases, [&spoken](const auto & alias) {return normalizeName(alias) == spoken;});
}

template<typename T>
const T * findByName(const std::vector<T> & entities, const std::string & spoken)
{
  const auto found = std::ranges::find_if(
    entities, [&spoken](const T & entity) {return matches(entity, spoken);});
  return found == entities.end() ? nullptr : &*found;
}

bool contains(const std::vector<std::string> & ids, const std::string & id)
{
  return std::ranges::find(ids, id) != ids.end();
}

// Adds the names that no entity of the list has yet.
void addMissing(const std::vector<Entity> & names, std::vector<Entity> & entities)
{
  for (const auto & name : names) {
    if (findByName(entities, normalizeName(name.displayName)) == nullptr) {
      entities.push_back(name);
    }
  }
}

// Whether a room is the other one or a part of it.
bool isInside(const std::vector<Room> & rooms, const std::string & roomId, const Room & whole)
{
  const auto room = std::ranges::find(rooms, roomId, &Room::id);
  return room->id == whole.id || room->partOfId == whole.id;
}

// What a comparison looks at, the greater the more so; std::nullopt if it is not known.
std::optional<double> measure(const ObjectType & object, std::string_view comparison)
{
  if (object.sizeCm) {
    const auto & [width, depth, height] = *object.sizeCm;
    if (comparison == "biggest") {
      return width * depth * height;
    }
    if (comparison == "smallest") {
      return -width * depth * height;
    }
    if (comparison == "thinnest") {
      return -std::min({width, depth, height});
    }
  }
  if (object.weightG) {
    if (comparison == "heaviest") {
      return *object.weightG;
    }
    if (comparison == "lightest") {
      return -*object.weightG;
    }
  }
  return std::nullopt;
}

Resolution resolution(
  const Entity & entity, std::vector<Pose2D> navPoses = {},
  std::optional<Point3D> surface = std::nullopt)
{
  return {entity.id, entity.displayName, std::move(navPoses), surface, {}, {}};
}

Resolution resolution(const Location & location)
{
  auto found = resolution(location, location.navPoses, location.surface);
  found.locationClass = location.locationClass;
  return found;
}

/// Whether she goes there to look for an object. Shelves are looked at with their
/// cabinet, and what is in the trash stays there.
[[nodiscard]] bool isTable(const Location & location)
{
  return location.surface && location.partOfId.empty() && location.locationClass != kContainer;
}

}  // namespace

std::optional<Kind> kindFromString(std::string_view text)
{
  std::string kind = normalizeName(text);
  if (kind.ends_with('s')) {
    kind.pop_back();
  }
  if (kind == "room") {
    return Kind::Rooms;
  }
  if (kind == "location") {
    return Kind::Locations;
  }
  if (kind == "person") {
    return Kind::Persons;
  }
  if (kind == "guest") {
    return Kind::Guests;
  }
  if (kind == "object") {
    return Kind::Objects;
  }
  if (kind == "drink") {
    return Kind::Drinks;
  }
  return std::nullopt;
}

std::string normalizeName(std::string_view text)
{
  std::string normalized;
  normalized.reserve(text.size());
  for (const char character : text) {
    const auto byte = static_cast<unsigned char>(character);
    const bool space = std::isspace(byte) || character == '_' || character == '-';
    if (space) {
      if (!normalized.empty() && normalized.back() != ' ') {
        normalized.push_back(' ');
      }
    } else {
      normalized.push_back(static_cast<char>(std::tolower(byte)));
    }
  }
  if (normalized.ends_with(' ')) {
    normalized.pop_back();
  }
  if (normalized.starts_with("the ")) {
    normalized.erase(0, 4);
  }
  return normalized;
}

WorldStateService::WorldStateService(Arena arena)
: m_arena{std::move(arena)}
{
}

const std::string & WorldStateService::frameId() const noexcept
{
  return m_arena.frameId;
}

std::optional<Resolution> WorldStateService::resolve(Kind kind, std::string_view spoken) const
{
  const std::string name = normalizeName(spoken);
  switch (kind) {
    case Kind::Rooms:
      if (const auto * room = findByName(m_arena.rooms, name)) {
        return resolution(*room, room->searchPoses);
      }
      break;
    case Kind::Locations:
      if (const auto * location = findByName(m_arena.locations, name)) {
        auto found = resolution(*location);
        for (const auto * shelf : shelvesOf(location->id)) {
          found.shelfIds.push_back(shelf->id);
        }
        return found;
      }
      break;
    case Kind::Persons:
      if (const auto * person = findByName(m_arena.personNames, name)) {
        return resolution(*person);
      }
      break;
    case Kind::Guests:
    case Kind::Objects:
    case Kind::Drinks:
      for (const auto & entity : vocabulary(kind)) {
        if (matches(entity, name)) {
          return resolution(entity);
        }
      }
      break;
  }
  return std::nullopt;
}

std::vector<Entity> WorldStateService::vocabulary(Kind kind) const
{
  switch (kind) {
    case Kind::Rooms:
      return {m_arena.rooms.begin(), m_arena.rooms.end()};
    case Kind::Locations: {
        std::vector<Entity> furniture;
        std::ranges::copy_if(
          m_arena.locations, std::back_inserter(furniture), &std::string::empty,
          &Location::partOfId);
        return furniture;
      }
    case Kind::Persons:
      return m_arena.personNames;
    case Kind::Guests: {
        auto guests = m_arena.personNames;
        addMissing(m_arena.guestNames, guests);
        return guests;
      }
    case Kind::Objects:
      return {m_arena.objects.begin(), m_arena.objects.end()};
    case Kind::Drinks: {
        std::vector<Entity> drinks;
        for (const auto & object : m_arena.objects) {
          if (object.categoryId == kDrinksCategory) {
            drinks.push_back(object);
          }
        }
        addMissing(m_arena.drinkNames, drinks);
        return drinks;
      }
  }
  return {};
}

std::optional<std::vector<std::string>> WorldStateService::searchPlan(
  std::string_view objectOrCategory, std::string_view room, bool needsSurface) const
{
  const std::string name = normalizeName(objectOrCategory);
  const auto * object = findByName(m_arena.objects, name);
  const auto * category = findByName(
    m_arena.categories, object == nullptr ? name : normalizeName(object->categoryId));
  const auto * onlyRoom = findByName(m_arena.rooms, normalizeName(room));
  if (category == nullptr || (onlyRoom == nullptr && !room.empty())) {
    return std::nullopt;
  }

  std::vector<std::string> places;
  const auto add = [&](const std::string & id) {
      const auto location = std::ranges::find(m_arena.locations, id, &Location::id);
      const bool isInRoom =
        onlyRoom == nullptr || isInside(m_arena.rooms, location->roomId, *onlyRoom);
      const bool isUseful = isInRoom && (!needsSurface || isTable(*location));
      if (isUseful && !contains(places, id)) {
        places.push_back(id);
      }
    };
  for (const auto & sighting : sightings(objectOrCategory, "")) {
    if (sighting.ownership == Ownership::AtLocation) {
      add(sighting.ownerId);
    }
  }
  const bool hasOwnPlaces = object != nullptr && !object->usualLocationIds.empty();
  std::ranges::for_each((hasOwnPlaces ? object : category)->usualLocationIds, add);
  if (onlyRoom != nullptr) {  // somebody said that it is there
    for (const auto & location : m_arena.locations) {
      if (isTable(location)) {
        add(location.id);
      }
    }
  }
  return places;
}

UpdateResult WorldStateService::updateObject(ObjectSighting sighting)
{
  const auto types = typeIds(sighting.typeId);
  if (types.empty()) {
    return UpdateResult::UnknownObject;
  }
  const bool isMissing = sighting.ownership == Ownership::Unknown;
  if (isMissing || sighting.ownership == Ownership::AtLocation) {
    const auto * location = findByName(m_arena.locations, normalizeName(sighting.ownerId));
    if (location == nullptr) {
      return UpdateResult::UnknownLocation;
    }
    sighting.ownerId = location->id;
  }
  if (isMissing) {
    std::erase_if(
      m_sightings, [&](const ObjectSighting & seen) {
        return seen.ownership == Ownership::AtLocation && seen.ownerId == sighting.ownerId &&
               contains(types, seen.typeId);
      });
    return UpdateResult::Ok;
  }
  const auto * object = findByName(m_arena.objects, normalizeName(sighting.typeId));
  if (object == nullptr) {  // a category is nowhere: its objects are
    return UpdateResult::UnknownObject;
  }
  sighting.typeId = object->id;
  std::erase_if(
    m_sightings, [object](const ObjectSighting & seen) {return seen.typeId == object->id;});
  m_sightings.push_back(std::move(sighting));
  return UpdateResult::Ok;
}

std::vector<ObjectSighting> WorldStateService::sightings(
  std::string_view objectOrCategory, std::string_view location) const
{
  const auto types = typeIds(objectOrCategory);
  const auto * place = findByName(m_arena.locations, normalizeName(location));
  std::vector<ObjectSighting> found;
  std::copy_if(
    m_sightings.rbegin(), m_sightings.rend(), std::back_inserter(found),
    [&](const ObjectSighting & seen) {
      const bool isThere = place != nullptr && seen.ownership == Ownership::AtLocation &&
      seen.ownerId == place->id;
      return (objectOrCategory.empty() || contains(types, seen.typeId)) &&
             (location.empty() || isThere);
    });
  return found;
}

std::optional<Destination> WorldStateService::destinationOf(std::string_view object) const
{
  const auto * type = findByName(m_arena.objects, normalizeName(object));
  if (type == nullptr) {
    return std::nullopt;
  }
  const auto & category = *std::ranges::find(
    m_arena.categories, type->categoryId, &ObjectType::id);
  const auto place = std::ranges::find(m_arena.locations, category.tidyToId, &Location::id);
  if (place == m_arena.locations.end()) {
    return std::nullopt;
  }
  auto shelves = shelvesOf(place->id);
  if (shelves.empty()) {
    return Destination{resolution(*place), place->id, {}};
  }

  const auto similarOn = [&](const Location * shelf) {
      return sightings(category.id, shelf->id).size();
    };
  const auto objectsOn = [this](const Location * shelf) {
      return sightings("", shelf->id).size();
    };
  const auto * best = *std::ranges::max_element(shelves, {}, similarOn);
  const bool hasSimilar = similarOn(best) > 0;
  if (!hasSimilar) {
    best = *std::ranges::min_element(shelves, {}, objectsOn);
  }
  Destination destination{
    resolution(*best), best->id, hasSimilar ? category.displayName : std::string{}};
  if (!best->isWithinReach) {
    std::erase_if(shelves, [](const Location * shelf) {return !shelf->isWithinReach;});
    destination.withinReachId = shelves.empty() ?
      std::string{} : (*std::ranges::min_element(shelves, {}, objectsOn))->id;
  }
  return destination;
}

std::vector<const Location *> WorldStateService::shelvesOf(std::string_view cabinetId) const
{
  std::vector<const Location *> shelves;
  for (const auto & location : m_arena.locations) {
    if (location.partOfId == cabinetId) {
      shelves.push_back(&location);
    }
  }
  return shelves;
}

std::optional<Resolution> WorldStateService::compareObjects(
  const std::vector<std::string> & typeIds, std::string_view comparison) const
{
  const ObjectType * best = nullptr;
  std::optional<double> most;
  for (const auto & object : m_arena.objects) {
    if (contains(typeIds, object.id)) {
      const auto value = measure(object, comparison);
      if (value > most) {  // std::nullopt is less than any number
        best = &object;
        most = value;
      }
    }
  }
  return best == nullptr ? std::nullopt : std::optional{resolution(*best)};
}

void WorldStateService::forgetObjects() noexcept
{
  m_sightings.clear();
}

std::vector<std::string> WorldStateService::typeIds(std::string_view objectOrCategory) const
{
  const std::string name = normalizeName(objectOrCategory);
  if (const auto * object = findByName(m_arena.objects, name)) {
    return {object->id};
  }
  std::vector<std::string> ids;
  if (const auto * category = findByName(m_arena.categories, name)) {
    for (const auto & object : m_arena.objects) {
      if (object.categoryId == category->id) {
        ids.push_back(object.id);
      }
    }
  }
  return ids;
}

}  // namespace justina_knowledge
