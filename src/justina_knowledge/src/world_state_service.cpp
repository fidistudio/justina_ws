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
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace justina_knowledge
{

namespace
{

constexpr std::string_view kDrinksCategory{"drinks"};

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

Resolution resolution(
  const Entity & entity, std::vector<Pose2D> navPoses = {},
  std::optional<Point3D> surface = std::nullopt)
{
  return {entity.id, entity.displayName, std::move(navPoses), surface};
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
        return resolution(*location, location->navPoses, location->surface);
      }
      break;
    case Kind::Persons:
      if (const auto * person = findByName(m_arena.personNames, name)) {
        return resolution(*person);
      }
      break;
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
    case Kind::Locations:
      return {m_arena.locations.begin(), m_arena.locations.end()};
    case Kind::Persons:
      return m_arena.personNames;
    case Kind::Objects:
      return {m_arena.objects.begin(), m_arena.objects.end()};
    case Kind::Drinks: {
        std::vector<Entity> drinks;
        for (const auto & object : m_arena.objects) {
          if (object.categoryId == kDrinksCategory) {
            drinks.push_back(object);
          }
        }
        return drinks;
      }
  }
  return {};
}

std::optional<std::vector<std::string>> WorldStateService::searchPlan(
  std::string_view objectOrCategory, std::string_view room) const
{
  const auto * type = findByName(m_arena.objects, normalizeName(objectOrCategory));
  if (type == nullptr) {
    type = findByName(m_arena.categories, normalizeName(objectOrCategory));
  } else if (type->usualLocationIds.empty()) {
    type = findByName(m_arena.categories, normalizeName(type->categoryId));
  }
  const auto * onlyRoom = findByName(m_arena.rooms, normalizeName(room));
  if (type == nullptr || (onlyRoom == nullptr && !room.empty())) {
    return std::nullopt;
  }
  auto places = type->usualLocationIds;
  if (onlyRoom != nullptr) {
    std::erase_if(
      places, [this, onlyRoom](const std::string & id) {
        return std::ranges::find(m_arena.locations, id, &Location::id)->roomId != onlyRoom->id;
      });
  }
  return places;
}

}  // namespace justina_knowledge
