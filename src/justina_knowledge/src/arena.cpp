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


#include "justina_knowledge/arena.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "yaml-cpp/yaml.h"

namespace justina_knowledge
{

namespace
{

// Fills the fields every entity shares. display_name defaults to the id.
void readEntity(const YAML::Node & yaml, Entity & entity)
{
  entity.id = yaml["id"].as<std::string>();
  entity.displayName = yaml["display_name"].as<std::string>(entity.id);
  if (yaml["aliases"]) {
    entity.aliases = yaml["aliases"].as<std::vector<std::string>>();
  }
}

// A pose is written [x, y, yaw].
std::vector<Pose2D> readPoses(const YAML::Node & yaml)
{
  std::vector<Pose2D> poses;
  if (!yaml) {
    return poses;
  }
  for (const auto & item : yaml) {
    const auto values = item.as<std::vector<double>>();
    if (values.size() != 3) {
      throw std::runtime_error{"a pose is written [x, y, yaw]"};
    }
    poses.push_back({values[0], values[1], values[2]});
  }
  return poses;
}

// A point is written [x, y, z].
std::optional<Point3D> readPoint(const YAML::Node & yaml)
{
  if (!yaml) {
    return std::nullopt;
  }
  const auto values = yaml.as<std::vector<double>>();
  if (values.size() != 3) {
    throw std::runtime_error{"a point is written [x, y, z]"};
  }
  return Point3D{values[0], values[1], values[2]};
}

template<typename T>
std::vector<T> readList(const YAML::Node & yaml, void (* readExtra)(const YAML::Node &, T &))
{
  std::vector<T> items;
  if (!yaml) {
    return items;
  }
  for (const auto & item : yaml) {
    T entity;
    readEntity(item, entity);
    readExtra(item, entity);
    items.push_back(std::move(entity));
  }
  return items;
}

void readRoom(const YAML::Node & yaml, Room & room)
{
  room.partOfId = yaml["part_of"].as<std::string>("");
  room.searchPoses = readPoses(yaml["search_poses"]);
}

void readLocation(const YAML::Node & yaml, Location & location)
{
  location.roomId = yaml["room"].as<std::string>();
  location.locationClass = yaml["class"].as<std::string>("");
  location.navPoses = readPoses(yaml["nav_poses"]);
  location.surface = readPoint(yaml["surface"]);
  if (location.navPoses.empty()) {
    throw std::runtime_error{"location '" + location.id + "' has no nav_poses"};
  }
}

// The shelves of a cabinet go after it, and share everything but their name and surface.
// The cabinet is seen whole from its nav_poses; a shelf may have closer ones, to reach it.
std::vector<Location> readLocations(const YAML::Node & yaml)
{
  std::vector<Location> locations;
  for (const auto & item : yaml) {
    Location location;
    readEntity(item, location);
    readLocation(item, location);
    locations.push_back(location);
    for (const auto & shelfItem : item["shelves"]) {
      Location shelf{location};
      shelf.aliases.clear();
      shelf.partOfId = location.id;
      readEntity(shelfItem, shelf);
      shelf.surface = readPoint(shelfItem["surface"]);
      shelf.isWithinReach = shelfItem["within_reach"].as<bool>(true);
      if (shelfItem["nav_poses"]) {
        shelf.navPoses = readPoses(shelfItem["nav_poses"]);
      }
      if (!shelf.surface) {
        throw std::runtime_error{"shelf '" + shelf.id + "' has no surface"};
      }
      locations.push_back(std::move(shelf));
    }
  }
  return locations;
}

void readCategory(const YAML::Node & yaml, ObjectType & category)
{
  category.tidyToId = yaml["tidy_to"].as<std::string>("");
  if (yaml["usual_locations"]) {
    category.usualLocationIds = yaml["usual_locations"].as<std::vector<std::string>>();
  }
}

void readObject(const YAML::Node & yaml, ObjectType & object)
{
  readCategory(yaml, object);
  object.categoryId = yaml["category"].as<std::string>();
  if (yaml["size_cm"]) {
    object.sizeCm = yaml["size_cm"].as<std::array<double, 3>>();
  }
  if (yaml["weight_g"]) {
    object.weightG = yaml["weight_g"].as<double>();
  }
}

// Person names may be plain strings: "- Alex".
std::vector<Entity> readNames(const YAML::Node & yaml)
{
  std::vector<Entity> names;
  if (!yaml) {
    return names;
  }
  for (const auto & item : yaml) {
    Entity name;
    if (item.IsScalar()) {
      name.displayName = item.as<std::string>();
      name.id = name.displayName;
    } else {
      readEntity(item, name);
    }
    names.push_back(std::move(name));
  }
  return names;
}

template<typename T>
std::set<std::string> uniqueIds(const std::vector<T> & entities, const char * kind)
{
  std::set<std::string> ids;
  for (const auto & entity : entities) {
    if (!ids.insert(entity.id).second) {
      throw std::runtime_error{std::string{kind} + " id '" + entity.id + "' repeats"};
    }
  }
  return ids;
}

void checkUsualLocations(
  const std::vector<ObjectType> & types, const std::set<std::string> & locations)
{
  for (const auto & type : types) {
    for (const auto & location : type.usualLocationIds) {
      if (!locations.contains(location)) {
        throw std::runtime_error{
                "'" + type.id + "' is usually in unknown location '" + location + "'"};
      }
    }
  }
}

// One level is enough, and then no room can contain itself.
void checkPartOf(const std::vector<Room> & rooms)
{
  for (const auto & room : rooms) {
    if (room.partOfId.empty()) {
      continue;
    }
    const auto whole = std::ranges::find(rooms, room.partOfId, &Room::id);
    if (whole == rooms.end() || !whole->partOfId.empty()) {
      throw std::runtime_error{
              "room '" + room.id + "' cannot be part of '" + room.partOfId + "'"};
    }
  }
}

void validate(const Arena & arena)
{
  const auto rooms = uniqueIds(arena.rooms, "room");
  const auto locations = uniqueIds(arena.locations, "location");
  const auto categories = uniqueIds(arena.categories, "category");
  uniqueIds(arena.objects, "object");
  uniqueIds(arena.personNames, "person name");
  uniqueIds(arena.guestNames, "guest name");
  uniqueIds(arena.drinkNames, "drink name");
  checkPartOf(arena.rooms);
  for (const auto & location : arena.locations) {
    if (!rooms.contains(location.roomId)) {
      throw std::runtime_error{
              "location '" + location.id + "' is in unknown room '" + location.roomId + "'"};
    }
  }
  checkUsualLocations(arena.categories, locations);
  checkUsualLocations(arena.objects, locations);
  for (const auto & category : arena.categories) {
    if (!category.tidyToId.empty() && !locations.contains(category.tidyToId)) {
      throw std::runtime_error{
              "'" + category.id + "' goes to unknown location '" + category.tidyToId + "'"};
    }
  }
  for (const auto & object : arena.objects) {
    if (!categories.contains(object.categoryId)) {
      throw std::runtime_error{
              "object '" + object.id + "' has unknown category '" + object.categoryId + "'"};
    }
  }
}

}  // namespace

Arena loadArena(const std::filesystem::path & file)
{
  try {
    const YAML::Node yaml = YAML::LoadFile(file.string());
    Arena arena;
    arena.frameId = yaml["frame_id"].as<std::string>("map");
    arena.rooms = readList<Room>(yaml["rooms"], readRoom);
    arena.locations = readLocations(yaml["locations"]);
    arena.categories = readList<ObjectType>(yaml["categories"], readCategory);
    arena.objects = readList<ObjectType>(yaml["objects"], readObject);
    arena.personNames = readNames(yaml["person_names"]);
    arena.guestNames = readNames(yaml["guest_names"]);
    arena.drinkNames = readNames(yaml["drink_names"]);
    validate(arena);
    return arena;
  } catch (const std::exception & error) {
    throw std::runtime_error{file.string() + ": " + error.what()};
  }
}

}  // namespace justina_knowledge
