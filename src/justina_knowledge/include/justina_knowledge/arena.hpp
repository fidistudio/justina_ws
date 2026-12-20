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

#include <filesystem>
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

/// Anything people can name: its id, the name the robot says and the ways
/// people say it.
struct Entity
{
  std::string id;
  std::string displayName;
  std::vector<std::string> aliases;
};

/// A zone of the arena, such as the kitchen.
struct Room : Entity
{
  std::vector<Pose2D> searchPoses;  // where to stand to look around the room
};

/// A piece of furniture or a place inside a room, such as the fridge.
struct Location : Entity
{
  std::string roomId;
  std::string locationClass;  // table, shelf, door...
  std::vector<Pose2D> navPoses;  // where to stand to reach it; at least one
};

/// An official object, such as a coke can, and its category.
struct ObjectType : Entity
{
  std::string categoryId;
};

/// The arena layer of the knowledge base: what the Setup Days announce.
struct Arena
{
  std::string frameId{"map"};
  std::vector<Room> rooms;
  std::vector<Location> locations;
  std::vector<Entity> categories;
  std::vector<ObjectType> objects;
  std::vector<Entity> personNames;
};

/// Reads an arena YAML file (see config/arenas). Throws std::runtime_error
/// with the file name and the reason if the file cannot be read, a field is
/// missing, an id repeats or a location names an unknown room.
[[nodiscard]] Arena loadArena(const std::filesystem::path & file);

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__ARENA_HPP_
