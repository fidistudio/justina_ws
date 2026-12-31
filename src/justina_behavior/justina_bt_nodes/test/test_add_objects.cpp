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

#include <string>
#include <vector>

#include "justina_bt_nodes/add_objects.hpp"

using justina_bt_nodes::addNewObjects;
using Detections = std::vector<justina_interfaces::msg::Detection>;

namespace
{

/// Objects in a row on a table, at those x (m).
[[nodiscard]] Detections at(
  const std::vector<double> & xs, const std::string & type = "coke", double score = 0.5)
{
  Detections objects;
  for (const auto x : xs) {
    auto & object = objects.emplace_back().detection;
    object.bbox.center.position.x = x;
    object.results.emplace_back().hypothesis.class_id = type;
    object.results.front().hypothesis.score = score;
  }
  return objects;
}

[[nodiscard]] std::string typeOf(const Detections::value_type & object)
{
  return object.detection.results.front().hypothesis.class_id;
}

}  // namespace

TEST(AddNewObjects, CountsAnObjectOfTwoViewsOnce)
{
  auto seen = at({0.0, 0.5});
  addNewObjects(seen, at({0.53, 0.9}));
  EXPECT_EQ(seen.size(), 3U);
}

TEST(AddNewObjects, TwoObjectsSideBySideAreTwo)
{
  Detections seen;
  addNewObjects(seen, at({0.0, 0.07}));
  EXPECT_EQ(seen.size(), 2U);
  addNewObjects(seen, at({0.01, 0.08, 0.15}));
  EXPECT_EQ(seen.size(), 3U);
}

TEST(AddNewObjects, TheBestViewSaysWhatItIs)
{
  auto seen = at({0.0}, "water", 0.4);
  addNewObjects(seen, at({0.02}, "coke", 0.8));
  addNewObjects(seen, at({0.01}, "chips", 0.6));
  ASSERT_EQ(seen.size(), 1U);
  EXPECT_EQ(typeOf(seen.front()), "coke");
}
