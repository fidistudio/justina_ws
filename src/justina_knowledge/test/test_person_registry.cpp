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

namespace
{

jk::PersonRegistry twoPeople()
{
  jk::PersonRegistry registry{0.4F};
  EXPECT_TRUE(registry.remember({.id = "Alex", .faceEmbedding = {1.0F, 0.0F, 0.0F}}));
  EXPECT_TRUE(registry.remember({.id = "Jane", .faceEmbedding = {0.0F, 2.0F, 0.0F}}));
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
  EXPECT_FALSE(jk::PersonRegistry{0.4F}.match(std::vector{1.0F}));
}

TEST(PersonRegistry, AFaceOfAnotherModelIsNobody)
{
  EXPECT_FALSE(twoPeople().match(std::vector{1.0F, 0.0F}));
}

TEST(PersonRegistry, TheSameNameReplacesThePerson)
{
  auto registry = twoPeople();
  EXPECT_TRUE(registry.remember({.id = "Alex", .faceEmbedding = {0.0F, 0.0F, 1.0F}}));
  EXPECT_FALSE(registry.match(std::vector{1.0F, 0.0F, 0.0F}));
  EXPECT_EQ(registry.match(std::vector{0.0F, 0.0F, 1.0F})->id, "Alex");
}

TEST(PersonRegistry, RejectsWhatItCouldNotRecognize)
{
  jk::PersonRegistry registry{0.4F};
  EXPECT_FALSE(registry.remember({.id = "", .faceEmbedding = {1.0F}}));
  EXPECT_FALSE(registry.remember({.id = "Alex", .faceEmbedding = {}}));
  EXPECT_FALSE(registry.remember({.id = "Alex", .faceEmbedding = {0.0F, 0.0F}}));
}

TEST(PersonRegistry, ForgetsEverybody)
{
  auto registry = twoPeople();
  EXPECT_EQ(registry.clear(), 2u);
  EXPECT_FALSE(registry.match(std::vector{1.0F, 0.0F, 0.0F}));
}
