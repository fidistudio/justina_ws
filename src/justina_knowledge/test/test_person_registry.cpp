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

#include <vector>

#include "justina_knowledge/person_registry.hpp"

namespace jk = justina_knowledge;
using Result = jk::RememberResult;

namespace
{

jk::PersonRegistry twoPeople()
{
  jk::PersonRegistry registry{0.4F, 0.5F};
  EXPECT_EQ(
    registry.remember({.id = "Alex", .faceEmbedding = {1.0F, 0.0F, 0.0F}}), Result::Added);
  EXPECT_EQ(
    registry.remember({.id = "Jane", .faceEmbedding = {0.0F, 2.0F, 0.0F}}), Result::Added);
  return registry;
}

}  // namespace

TEST(PersonRegistry, FindsTheMostSimilarFace)
{
  const auto match = twoPeople().match(std::vector{3.0F, 4.0F, 0.0F});
  ASSERT_TRUE(match);
  EXPECT_EQ(match->id, "Jane");
  EXPECT_FLOAT_EQ(match->score, 0.8F);  // whatever the length of the embeddings
}

TEST(PersonRegistry, AStrangerIsNobody)
{
  EXPECT_FALSE(twoPeople().match(std::vector{0.1F, 0.1F, 1.0F}));
  EXPECT_FALSE(jk::PersonRegistry(0.4F, 0.5F).match(std::vector{1.0F}));
}

TEST(PersonRegistry, AFaceOfAnotherModelIsNobody)
{
  EXPECT_FALSE(twoPeople().match(std::vector{1.0F, 0.0F}));
}

TEST(PersonRegistry, ANewFaceWithANewNameIsAnotherPerson)
{
  auto registry = twoPeople();
  EXPECT_EQ(
    registry.remember({.id = "Robin", .faceEmbedding = {0.0F, 0.0F, 1.0F}}), Result::Added);
  EXPECT_EQ(registry.clear(), 3u);
}

TEST(PersonRegistry, TheSameFaceWithTheSameNameIsUpdated)
{
  auto registry = twoPeople();
  EXPECT_EQ(
    registry.remember({.id = "Alex", .faceEmbedding = {0.8F, 0.0F, 0.6F}}), Result::Updated);
  EXPECT_FLOAT_EQ(registry.match(std::vector{0.8F, 0.0F, 0.6F})->score, 1.0F);
  EXPECT_EQ(registry.clear(), 2u);
}

TEST(PersonRegistry, TheSameFaceWithAnotherNameIsRenamed)
{
  auto registry = twoPeople();
  EXPECT_EQ(
    registry.remember({.id = "Axel", .faceEmbedding = {1.0F, 0.0F, 0.1F}}), Result::Renamed);
  EXPECT_EQ(registry.match(std::vector{1.0F, 0.0F, 0.0F})->id, "Axel");
  EXPECT_EQ(registry.clear(), 2u);
}

TEST(PersonRegistry, ANameOfSomebodyElseChangesNothing)
{
  auto registry = twoPeople();
  // A stranger, and then Jane.
  EXPECT_EQ(
    registry.remember({.id = "Alex", .faceEmbedding = {0.0F, 0.0F, 1.0F}}), Result::NameTaken);
  EXPECT_EQ(
    registry.remember({.id = "Alex", .faceEmbedding = {0.0F, 1.0F, 0.0F}}), Result::NameTaken);
  EXPECT_EQ(registry.match(std::vector{1.0F, 0.0F, 0.0F})->id, "Alex");
  EXPECT_EQ(registry.match(std::vector{0.0F, 1.0F, 0.0F})->id, "Jane");
  EXPECT_EQ(registry.clear(), 2u);
}

TEST(PersonRegistry, ALookAlikeKeepsTheOtherName)
{
  auto registry = twoPeople();
  // 0.45 is enough to recognize Alex, but not to take the name away.
  EXPECT_EQ(
    registry.remember({.id = "Axel", .faceEmbedding = {0.45F, 0.0F, 0.893F}}), Result::Added);
  EXPECT_EQ(registry.match(std::vector{1.0F, 0.0F, 0.0F})->id, "Alex");
}

TEST(PersonRegistry, WhatIsNotSaidAgainIsKept)
{
  jk::PersonRegistry registry{0.4F, 0.5F};
  EXPECT_EQ(
    registry.remember(
      {.id = "Alex", .role = "GUEST", .favoriteDrink = "coke", .description = "wearing a red shirt",
        .faceEmbedding = {1.0F}}), Result::Added);
  EXPECT_EQ(
    registry.remember({.id = "Axel", .favoriteDrink = "milk", .faceEmbedding = {1.0F}}),
    Result::Renamed);
  const auto person = registry.find("Axel");
  ASSERT_TRUE(person);
  EXPECT_EQ(person->role, "GUEST");
  EXPECT_EQ(person->favoriteDrink, "milk");
  EXPECT_EQ(person->description, "wearing a red shirt");
  EXPECT_FALSE(registry.find("Alex"));
}

TEST(PersonRegistry, RejectsWhatItCouldNotRecognize)
{
  jk::PersonRegistry registry{0.4F, 0.5F};
  EXPECT_EQ(registry.remember({.id = "", .faceEmbedding = {1.0F}}), Result::Invalid);
  EXPECT_EQ(registry.remember({.id = "Alex", .faceEmbedding = {}}), Result::Invalid);
  EXPECT_EQ(registry.remember({.id = "Alex", .faceEmbedding = {0.0F, 0.0F}}), Result::Invalid);
}

TEST(PersonRegistry, ForgetsEverybody)
{
  auto registry = twoPeople();
  EXPECT_EQ(registry.clear(), 2u);
  EXPECT_FALSE(registry.match(std::vector{1.0F, 0.0F, 0.0F}));
}
