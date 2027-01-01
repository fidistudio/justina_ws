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

#include <algorithm>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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
  EXPECT_EQ(jk::kindFromString("guests"), jk::Kind::Guests);
  EXPECT_FALSE(jk::kindFromString("planets"));
}

TEST(LoadArena, RejectsALocationInAnUnknownRoom)
{
  EXPECT_THROW(
    static_cast<void>(jk::loadArena(std::filesystem::path{TEST_DIR} / "broken_arena.yaml")),
    std::runtime_error);
  EXPECT_THROW(static_cast<void>(jk::loadArena("no_such_file.yaml")), std::runtime_error);
}

TEST(LoadArena, RejectsARoomThatIsPartOfItself)
{
  EXPECT_THROW(
    static_cast<void>(jk::loadArena(std::filesystem::path{TEST_DIR} / "nested_room.yaml")),
    std::runtime_error);
}

TEST(LoadArena, RejectsAnUnknownUsualLocation)
{
  EXPECT_THROW(
    static_cast<void>(jk::loadArena(std::filesystem::path{TEST_DIR} / "lost_category.yaml")),
    std::runtime_error);
}

TEST(LoadArena, RejectsACategoryThatGoesNowhere)
{
  EXPECT_THROW(
    static_cast<void>(jk::loadArena(std::filesystem::path{TEST_DIR} / "nowhere_to_tidy.yaml")),
    std::runtime_error);
}

TEST(WorldStateService, ResolvesALocationByAlias)
{
  const auto world = labWorld();
  const auto fridge = world.resolve(jk::Kind::Locations, "the Refrigerator");
  ASSERT_TRUE(fridge);
  EXPECT_EQ(fridge->entityId, "fridge");
  ASSERT_EQ(fridge->navPoses.size(), 1u);
  EXPECT_DOUBLE_EQ(fridge->navPoses[0].x, 3.8);
  EXPECT_EQ(world.frameId(), "map");
}

TEST(WorldStateService, ResolvesARoomToItsSearchPoses)
{
  const auto room = labWorld().resolve(jk::Kind::Rooms, "laboratory");
  ASSERT_TRUE(room);
  EXPECT_EQ(room->entityId, "lab");
  EXPECT_FALSE(room->navPoses.empty());
}

// People say one name for a room or a place, and "location" is asked first.
TEST(WorldStateService, ARoomAndALocationNeverShareAName)
{
  const auto world = labWorld();
  for (const auto & room : world.vocabulary(jk::Kind::Rooms)) {
    EXPECT_FALSE(world.resolve(jk::Kind::Locations, room.id)) << room.id;
    for (const auto & alias : room.aliases) {
      EXPECT_FALSE(world.resolve(jk::Kind::Locations, alias)) << alias;
    }
  }
}

TEST(WorldStateService, UnknownNamesAreNotFound)
{
  const auto world = labWorld();
  EXPECT_FALSE(world.resolve(jk::Kind::Locations, "kitchen"));
  EXPECT_FALSE(world.resolve(jk::Kind::Rooms, "fridge"));  // a location, not a room
}

TEST(WorldStateService, OnlyFurnitureHasASurface)
{
  const auto world = labWorld();
  const auto desk = world.resolve(jk::Kind::Locations, "computer desk");
  ASSERT_TRUE(desk && desk->surface);
  EXPECT_DOUBLE_EQ(desk->surface->z, 0.75);
  EXPECT_FALSE(world.resolve(jk::Kind::Locations, "hallway")->surface);
}

TEST(WorldStateService, AnObjectIsWhereItsCategoryUnlessItHasItsOwnPlace)
{
  auto arena = jk::loadArena(std::filesystem::path{ARENAS_DIR} / "biorobotics_lab.yaml");
  arena.categories.at(0).usualLocationIds = {"fridge", "white_table"};  // drinks
  arena.objects.at(1).usualLocationIds = {"shelf"};  // water
  const jk::WorldStateService world{std::move(arena)};
  using Places = std::vector<std::string>;
  EXPECT_EQ(world.searchPlan("coca cola", ""), (Places{"fridge", "white_table"}));
  EXPECT_EQ(world.searchPlan("water", ""), Places{"shelf"});
  EXPECT_EQ(world.searchPlan("a drink", ""), std::nullopt);
  EXPECT_EQ(world.searchPlan("drink", "the office"), (Places{"white_table", "desk"}));
  EXPECT_EQ(world.searchPlan("banana", ""), std::nullopt);
  EXPECT_EQ(world.searchPlan("coke", "bathroom"), std::nullopt);
}

TEST(WorldStateService, ASearchPlanStaysInTheRoom)
{
  auto arena = jk::loadArena(std::filesystem::path{ARENAS_DIR} / "biorobotics_lab.yaml");
  arena.categories.at(0).usualLocationIds = {"white_table", "fridge"};
  const jk::WorldStateService world{std::move(arena)};
  using Places = std::vector<std::string>;
  EXPECT_EQ(
    world.searchPlan("coke", "kitchen"), (Places{"fridge", "dining_table", "work_desk"}));
  EXPECT_EQ(world.searchPlan("coke", "kitchen", true), (Places{"dining_table", "work_desk"}));
  EXPECT_EQ(world.searchPlan("coke", "bedroom"), Places{"bedside_table"});
  EXPECT_EQ(
    world.searchPlan("coke", "lab"),
    (Places{"white_table", "fridge", "dining_table", "coffee_table", "tv_stand", "desk",
      "work_desk", "bedside_table"}));
}

TEST(WorldStateService, DrinksAreTheObjectsOfTheDrinksCategory)
{
  const auto world = labWorld();
  const auto drinks = world.vocabulary(jk::Kind::Drinks);
  ASSERT_GE(drinks.size(), 2u);
  EXPECT_EQ(drinks[0].id, "coke");
  EXPECT_EQ(drinks[0].categoryId, "drinks");
  EXPECT_EQ(world.vocabulary(jk::Kind::Objects).size(), 11u);
  EXPECT_EQ(world.resolve(jk::Kind::Drinks, "coca cola")->entityId, "coke");
  EXPECT_FALSE(world.resolve(jk::Kind::Drinks, "chips"));
}

TEST(WorldStateService, PersonNamesComeFromPlainStrings)
{
  const auto world = labWorld();
  EXPECT_EQ(world.resolve(jk::Kind::Persons, "alex")->displayName, "Alex");
  EXPECT_EQ(world.vocabulary(jk::Kind::Persons).size(), 12u);
}

TEST(WorldStateService, AGuestMayHaveMoreNamesAndDrinksWithoutRepeating)
{
  auto arena = jk::loadArena(std::filesystem::path{ARENAS_DIR} / "biorobotics_lab.yaml");
  arena.guestNames = {{.id = "alex", .displayName = "alex"}, {.id = "Emma", .displayName = "Emma"}};
  arena.drinkNames = {
    {.id = "Coca Cola", .displayName = "Coca Cola"}, {.id = "iced tea", .displayName = "iced tea"}};
  const jk::WorldStateService world{std::move(arena)};
  EXPECT_EQ(world.vocabulary(jk::Kind::Guests).size(), 13u);
  EXPECT_EQ(world.vocabulary(jk::Kind::Drinks).size(), 3u);
  EXPECT_EQ(world.resolve(jk::Kind::Drinks, "iced tea")->entityId, "iced tea");
  EXPECT_FALSE(world.resolve(jk::Kind::Persons, "Emma"));
  EXPECT_FALSE(world.resolve(jk::Kind::Objects, "iced tea"));
}

namespace
{

using Places = std::vector<std::string>;

// The drinks are usually on the white table (biorobotics_lab).
class ObjectMemory : public testing::Test
{
protected:
  [[nodiscard]] jk::UpdateResult update(
    const std::string & object, jk::Ownership ownership, const std::string & owner)
  {
    return m_world.updateObject({object, ownership, owner, {}});
  }

  void see(const std::string & object, const std::string & location)
  {
    EXPECT_EQ(update(object, jk::Ownership::AtLocation, location), jk::UpdateResult::Ok);
  }

  void miss(const std::string & object, const std::string & location)
  {
    EXPECT_EQ(update(object, jk::Ownership::Unknown, location), jk::UpdateResult::Ok);
  }

  jk::WorldStateService m_world{labWorld()};
};

}  // namespace

TEST_F(ObjectMemory, TheLastPlaceComesBeforeTheUsualOnes)
{
  see("coca cola", "the computer desk");
  EXPECT_EQ(m_world.searchPlan("coke", ""), (Places{"desk", "white_table"}));
  EXPECT_EQ(m_world.searchPlan("water", ""), Places{"white_table"});
  see("coke", "work_desk");
  EXPECT_EQ(m_world.searchPlan("coke", ""), (Places{"work_desk", "white_table"}));
  see("coke", "white_table");
  EXPECT_EQ(m_world.searchPlan("coke", ""), Places{"white_table"});
}

TEST_F(ObjectMemory, ACategoryIsWhereItsObjectsWereSeen)
{
  see("coke", "desk");
  see("chips", "shelf");
  see("water", "work_desk");
  EXPECT_EQ(m_world.searchPlan("drinks", ""), (Places{"work_desk", "desk", "white_table"}));
}

TEST_F(ObjectMemory, AnObjectInAHandIsAtNoPlace)
{
  see("coke", "desk");
  EXPECT_EQ(update("coke", jk::Ownership::HeldByRobot, "left_arm"), jk::UpdateResult::Ok);
  EXPECT_EQ(m_world.searchPlan("coke", ""), Places{"white_table"});
  const auto sightings = m_world.sightings("coke", "");
  ASSERT_EQ(sightings.size(), 1u);
  EXPECT_EQ(sightings[0].ownerId, "left_arm");
}

TEST_F(ObjectMemory, OnlyForgetsAnObjectThatIsNotWhereItWasLastSeen)
{
  see("coke", "desk");
  miss("coke", "white_table");
  EXPECT_EQ(m_world.searchPlan("coke", ""), (Places{"desk", "white_table"}));
  miss("coke", "desk");
  EXPECT_EQ(m_world.searchPlan("coke", ""), Places{"white_table"});
}

TEST_F(ObjectMemory, WithoutACategoryAtAPlaceNoneOfItsObjectsIsThere)
{
  see("coke", "desk");
  see("chips", "desk");
  miss("drinks", "desk");
  const auto sightings = m_world.sightings("", "desk");
  ASSERT_EQ(sightings.size(), 1u);
  EXPECT_EQ(sightings[0].typeId, "chips");
}

TEST_F(ObjectMemory, ToTakeAnObjectThePlaceNeedsASurface)
{
  see("coke", "shelf");
  EXPECT_EQ(m_world.searchPlan("coke", ""), (Places{"shelf", "white_table"}));
  EXPECT_EQ(m_world.searchPlan("coke", "", true), Places{"white_table"});
}

TEST_F(ObjectMemory, FiltersTheSightings)
{
  see("coke", "desk");
  see("water", "white_table");
  see("chips", "desk");
  EXPECT_EQ(m_world.sightings("", "").size(), 3u);
  EXPECT_EQ(m_world.sightings("", "").front().typeId, "chips");  // the last one
  EXPECT_EQ(m_world.sightings("drinks", "").size(), 2u);
  EXPECT_EQ(m_world.sightings("drinks", "desk").size(), 1u);
  EXPECT_TRUE(m_world.sightings("banana", "").empty());
  EXPECT_TRUE(m_world.sightings("", "kitchen").empty());
}

TEST_F(ObjectMemory, RejectsUnknownNames)
{
  using enum jk::Ownership;
  EXPECT_EQ(update("banana", AtLocation, "desk"), jk::UpdateResult::UnknownObject);
  EXPECT_EQ(update("drinks", AtLocation, "desk"), jk::UpdateResult::UnknownObject);
  EXPECT_EQ(update("coke", AtLocation, "kitchen"), jk::UpdateResult::UnknownLocation);
  EXPECT_EQ(update("coke", Unknown, ""), jk::UpdateResult::UnknownLocation);
  EXPECT_TRUE(m_world.sightings("", "").empty());
}

// In biorobotics_lab the shelves of the pantry are middle, low and top, and the arm only
// reaches the first one.
class TidyUp : public ObjectMemory
{
protected:
  /// Location and what is similar there; empty if the object goes nowhere.
  [[nodiscard]] std::pair<std::string, std::string> destinationOf(const std::string & object)
  {
    const auto destination = m_world.destinationOf(object);
    return destination ?
           std::pair{destination->place.entityId, destination->similarName} :
           std::pair<std::string, std::string>{};
  }
};

TEST_F(TidyUp, AShelfMayBeReachedFromCloserThanItsCabinetIsSeen)
{
  const auto cabinet = m_world.resolve(jk::Kind::Locations, "pantry");
  const auto middle = m_world.resolve(jk::Kind::Locations, "pantry_middle");
  ASSERT_TRUE(cabinet && middle);
  EXPECT_LT(middle->navPoses.at(0).y, cabinet->navPoses.at(0).y);
}

using Destination = std::pair<std::string, std::string>;

TEST_F(TidyUp, WhatDoesNotGoInACabinetHasOnePlace)
{
  EXPECT_EQ(destinationOf("the bleach"), Destination("trash_bin", ""));
  EXPECT_EQ(destinationOf("mug"), Destination("dishwasher", ""));
  EXPECT_EQ(destinationOf("banana"), Destination());
}

TEST_F(TidyUp, WhatIsInTheTrashStaysThere)
{
  const auto bin = m_world.resolve(jk::Kind::Locations, "trash bin");
  EXPECT_EQ(bin->locationClass, "container");
  EXPECT_TRUE(bin->surface);
  see("bleach", "trash_bin");
  EXPECT_EQ(std::ranges::count(*m_world.searchPlan("bleach", "", true), "trash_bin"), 0);
  EXPECT_EQ(std::ranges::count(*m_world.searchPlan("bleach", "kitchen", true), "trash_bin"), 0);
}

TEST_F(TidyUp, SimilarObjectsGoTogether)
{
  see("coke", "pantry_top");
  see("mustard", "pantry_middle");
  see("chips", "desk");
  EXPECT_EQ(destinationOf("water"), Destination("pantry_top", "drinks"));
  EXPECT_EQ(destinationOf("sugar"), Destination("pantry_middle", "food"));
}

TEST_F(TidyUp, WhatGoesOnAShelfOutOfReachIsLeftOnAnother)
{
  see("coke", "pantry_top");
  const auto water = m_world.destinationOf("water");
  EXPECT_EQ(water->place.entityId, "pantry_top");
  EXPECT_EQ(water->withinReachId, "pantry_middle");
  see("mustard", "pantry_middle");
  EXPECT_EQ(m_world.destinationOf("sugar")->withinReachId, "pantry_middle");
  EXPECT_EQ(m_world.destinationOf("bleach")->withinReachId, "trash_bin");
}

TEST_F(TidyUp, WithoutSimilarObjectsItGoesWhereThereAreFewest)
{
  EXPECT_EQ(destinationOf("apple"), Destination("pantry_middle", "")) << "the first empty one";
  see("mustard", "pantry_middle");
  EXPECT_EQ(destinationOf("apple"), Destination("pantry_low", ""));
  see("coke", "pantry_low");
  see("water", "pantry_low");
  see("chips", "pantry_top");
  see("sugar", "pantry_top");
  EXPECT_EQ(destinationOf("apple"), Destination("pantry_middle", ""));
}

TEST_F(TidyUp, TheShelvesBelongToTheirCabinet)
{
  EXPECT_EQ(
    m_world.resolve(jk::Kind::Locations, "pantry")->shelfIds,
    (Places{"pantry_middle", "pantry_low", "pantry_top"}));
  EXPECT_TRUE(m_world.resolve(jk::Kind::Locations, "pantry_top")->shelfIds.empty());
  for (const auto & location : m_world.vocabulary(jk::Kind::Locations)) {
    EXPECT_NE(location.id, "pantry_top") << "nobody asks for a shelf";
  }
}

TEST_F(TidyUp, SheDoesNotTakeAnObjectFromAShelfYet)
{
  see("coke", "pantry_top");
  EXPECT_EQ(m_world.searchPlan("coke", "", true), Places{"white_table"});
}

TEST_F(ObjectMemory, ForgetsEverything)
{
  see("coke", "desk");
  m_world.forgetObjects();
  EXPECT_EQ(m_world.searchPlan("coke", ""), Places{"white_table"});
}

TEST(WorldStateService, ComparesObjectsBySizeAndWeight)
{
  const auto world = labWorld();
  const auto best = [&world](const std::string & comparison) {
      const auto object = world.compareObjects({"water", "chips", "coke"}, comparison);
      return object ? object->entityId : "";
    };
  EXPECT_EQ(best("biggest"), "chips");
  EXPECT_EQ(best("smallest"), "coke");
  EXPECT_EQ(best("thinnest"), "water");
  EXPECT_EQ(best("heaviest"), "water");
  EXPECT_EQ(best("lightest"), "chips");
  EXPECT_EQ(best("tastiest"), "");
  EXPECT_EQ(world.compareObjects({"coke"}, "biggest")->entityId, "coke") << "only those seen";
  EXPECT_FALSE(world.compareObjects({}, "biggest"));
}
