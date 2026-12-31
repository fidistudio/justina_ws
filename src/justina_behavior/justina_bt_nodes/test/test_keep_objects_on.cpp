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

#include <cstddef>
#include <vector>

#include "justina_bt_nodes/keep_objects_on.hpp"

namespace
{

/// How many objects with the center at that place are on a shelf of 1 m high and 1 m wide.
[[nodiscard]] std::size_t countAt(double x, double z)
{
  std::vector<justina_interfaces::msg::Detection> objects(1);
  objects.front().detection.bbox.center.position.x = x;
  objects.front().detection.bbox.center.position.z = z;
  geometry_msgs::msg::Point shelf;
  shelf.z = 1.0;
  return justina_bt_nodes::objectsOn(objects, shelf, 0.5, 0.3).size();
}

}  // namespace

TEST(ObjectsOn, KeepsWhatIsOnTheShelf)
{
  EXPECT_EQ(countAt(0.0, 1.06), 1U);
  EXPECT_EQ(countAt(-0.4, 0.98), 1U) << "a fork, with the error of the camera";
}

TEST(ObjectsOn, LeavesOutTheOtherShelvesAndFurniture)
{
  EXPECT_EQ(countAt(0.0, 1.4), 0U);
  EXPECT_EQ(countAt(0.0, 0.75), 0U);
  EXPECT_EQ(countAt(0.8, 1.06), 0U);
}
