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

#include "justina_manipulation/hand_watcher.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using justina_manipulation::countPointsUnderHand;

namespace
{

[[nodiscard]] sensor_msgs::msg::PointCloud2 makeCloud(const std::vector<Eigen::Vector3f> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier{cloud};
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> to{cloud, "x"};
  for (const auto & point : points) {
    to[0] = point.x();
    to[1] = point.y();
    to[2] = point.z();
    ++to;
  }
  return cloud;
}

}  // namespace

TEST(HandWatcher, CountsOnlyWhatHangsFromTheHand)
{
  const auto cloud = makeCloud({
    {0.0F, 0.0F, -0.2F}, {0.05F, -0.1F, -0.3F},    // the bag
    {0.0F, 0.0F, -0.05F},                          // the hand of the person
    {0.45F, 0.0F, -0.2F},                          // the person
    {0.0F, 0.0F, -0.8F}});                         // the floor

  EXPECT_EQ(countPointsUnderHand(cloud, Eigen::Isometry3d::Identity()), 2U);
}

TEST(HandWatcher, TakesThePointsToTheHand)
{
  Eigen::Isometry3d fromCloud = Eigen::Isometry3d::Identity();
  fromCloud.translation().z() = -0.8;

  EXPECT_EQ(countPointsUnderHand(makeCloud({{0.0F, 0.0F, 0.6F}}), fromCloud), 1U);
}

TEST(HandWatcher, AnEmptyCloudHasNoBag)
{
  EXPECT_EQ(countPointsUnderHand(makeCloud({}), Eigen::Isometry3d::Identity()), 0U);
}
