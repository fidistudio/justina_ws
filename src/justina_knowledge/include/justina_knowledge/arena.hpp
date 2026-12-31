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


#ifndef JUSTINA_KNOWLEDGE__ARENA_HPP_
#define JUSTINA_KNOWLEDGE__ARENA_HPP_

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace justina_knowledge
{

/// A pose on the floor, in the arena's frame: metres and radians.
struct Pose2D
{
  double x{};
  double y{};
  double yaw{};
};

/// A point in the arena's frame: metres.
struct Point3D
{
  double x{};
  double y{};
  double z{};
};

/// Anything people can name: its id, the name the robot says and the ways
/// people say it.
struct Entity
{
  std::string id;
  std::string displayName;
  std::vector<std::string> aliases;
  std::string categoryId;  // objects only, such as drinks
};

/// An object, or a category of objects.
struct ObjectType : Entity
{
  // Where it usually is, best place first. An object without any is where its
  // category is.
  std::vector<std::string> usualLocationIds;
  // Only to compare objects, if somebody measured them.
  std::optional<std::array<double, 3>> sizeCm;
  std::optional<double> weightG;
  std::string tidyToId;  // categories only: the location where it goes when she tidies up
};

/// A zone of the arena, such as the kitchen.
struct Room : Entity
{
  std::string partOfId;  // the room that contains it, such as the lab; empty if none
  std::vector<Pose2D> searchPoses;  // where to stand to look around the room
};

/// A piece of furniture or a place inside a room, such as the fridge. Each shelf of a
/// cabinet is a location too, right after its cabinet and with its nav_poses.
struct Location : Entity
{
  std::string roomId;
  std::string locationClass;  // table, shelf, door...
  std::vector<Pose2D> navPoses;  // where to stand to reach it; at least one
  std::optional<Point3D> surface;  // where to take and leave objects, if it has one
  std::string partOfId;  // only for a shelf: the cabinet that it is in
  bool isWithinReach{true};  // only for a shelf: if the arm can leave something on it
};

/// The arena layer of the knowledge base: what the Setup Days announce.
struct Arena
{
  std::string frameId{"map"};
  std::vector<Room> rooms;
  std::vector<Location> locations;
  std::vector<ObjectType> categories;
  std::vector<ObjectType> objects;
  std::vector<Entity> personNames;
  std::vector<Entity> guestNames;  // more names, only for the guests of HRI
  std::vector<Entity> drinkNames;  // what a guest may like, also if it is not an object
};

/// Reads an arena YAML file (see config/arenas). Throws std::runtime_error
/// with the file name and the reason if the file cannot be read, a field is
/// missing, an id repeats, something names an unknown room, category or
/// location, or a room is part of one that is itself part of another.
[[nodiscard]] Arena loadArena(const std::filesystem::path & file);

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__ARENA_HPP_
