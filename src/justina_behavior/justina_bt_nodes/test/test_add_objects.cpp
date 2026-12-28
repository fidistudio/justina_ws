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

#include "justina_bt_nodes/add_objects.hpp"

using justina_bt_nodes::addNewObjects;

namespace
{

/// Objects in a row on a table, at those x (m).
[[nodiscard]] std::vector<geometry_msgs::msg::Point> at(const std::vector<double> & xs)
{
  std::vector<geometry_msgs::msg::Point> points;
  for (const auto x : xs) {
    points.emplace_back().x = x;
  }
  return points;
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
  std::vector<geometry_msgs::msg::Point> seen;
  addNewObjects(seen, at({0.0, 0.07}));
  EXPECT_EQ(seen.size(), 2U);
  addNewObjects(seen, at({0.01, 0.08, 0.15}));
  EXPECT_EQ(seen.size(), 3U);
}
