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


#include <gtest/gtest.h>

#include <filesystem>
#include <stdexcept>
#include <string>

#include "justina_knowledge/arena.hpp"
#include "justina_knowledge/world_state_service.hpp"

namespace jk = justina_knowledge;

namespace
{

jk::WorldStateService labWorld()
{
  return jk::WorldStateService{jk::loadArena(std::filesystem::path{ARENAS_DIR} /
           "biorobotics_lab.yaml")};
}

}  // namespace

TEST(NormalizeName, IgnoresCaseSeparatorsAndTheArticle)
{
  EXPECT_EQ(jk::normalizeName("  The  Dining_Table "), "dining table");
  EXPECT_EQ(jk::normalizeName("pc-desk"), "pc desk");
  EXPECT_EQ(jk::normalizeName("theater"), "theater");
}

TEST(KindFromString, TakesSingularAndPlural)
{
  EXPECT_EQ(jk::kindFromString("location"), jk::Kind::Locations);
  EXPECT_EQ(jk::kindFromString("Rooms"), jk::Kind::Rooms);
  EXPECT_EQ(jk::kindFromString("drinks"), jk::Kind::Drinks);
  EXPECT_FALSE(jk::kindFromString("planets"));
}

TEST(LoadArena, RejectsALocationInAnUnknownRoom)
{
  EXPECT_THROW(
    static_cast<void>(jk::loadArena(std::filesystem::path{TEST_DIR} / "broken_arena.yaml")),
    std::runtime_error);
  EXPECT_THROW(static_cast<void>(jk::loadArena("no_such_file.yaml")), std::runtime_error);
}

TEST(WorldStateService, ResolvesALocationByAlias)
{
  const auto world = labWorld();
  const auto fridge = world.resolve(jk::Kind::Locations, "the Refrigerator");
  ASSERT_TRUE(fridge);
  EXPECT_EQ(fridge->entityId, "fridge");
  ASSERT_EQ(fridge->navPoses.size(), 1u);
  EXPECT_DOUBLE_EQ(fridge->navPoses[0].x, -4.3);
  EXPECT_EQ(world.frameId(), "map");
}

TEST(WorldStateService, ResolvesARoomToItsSearchPoses)
{
  const auto room = labWorld().resolve(jk::Kind::Rooms, "laboratory");
  ASSERT_TRUE(room);
  EXPECT_EQ(room->entityId, "lab");
  EXPECT_FALSE(room->navPoses.empty());
}

TEST(WorldStateService, UnknownNamesAreNotFound)
{
  const auto world = labWorld();
  EXPECT_FALSE(world.resolve(jk::Kind::Locations, "kitchen"));
  EXPECT_FALSE(world.resolve(jk::Kind::Rooms, "fridge"));  // a location, not a room
}

TEST(WorldStateService, DrinksAreTheObjectsOfTheDrinksCategory)
{
  const auto world = labWorld();
  const auto drinks = world.vocabulary(jk::Kind::Drinks);
  ASSERT_EQ(drinks.size(), 2u);
  EXPECT_EQ(drinks[0].id, "coke");
  EXPECT_EQ(drinks[0].categoryId, "drinks");
  EXPECT_EQ(world.vocabulary(jk::Kind::Objects).size(), 3u);
  EXPECT_EQ(world.resolve(jk::Kind::Drinks, "coca cola")->entityId, "coke");
  EXPECT_FALSE(world.resolve(jk::Kind::Drinks, "chips"));
}

TEST(WorldStateService, PersonNamesComeFromPlainStrings)
{
  const auto world = labWorld();
  EXPECT_EQ(world.resolve(jk::Kind::Persons, "alex")->displayName, "Alex");
  EXPECT_EQ(world.vocabulary(jk::Kind::Persons).size(), 12u);
}
