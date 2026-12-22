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
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "justina_perception/depth_projection.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using justina_perception::PlacedBox;
using justina_perception::projectDepth;

namespace
{

/// An 8x6 image that sees a wall at `depth`.
template<typename Depth>
sensor_msgs::msg::Image makeWall(const std::string & encoding, Depth depth)
{
  sensor_msgs::msg::Image image;
  image.header.frame_id = "camera";
  image.encoding = encoding;
  image.width = 8;
  image.height = 6;
  image.step = image.width * sizeof(Depth);
  const std::vector<Depth> pixels(image.width * image.height, depth);
  image.data.resize(pixels.size() * sizeof(Depth));
  std::memcpy(image.data.data(), pixels.data(), image.data.size());
  return image;
}

/// Focal length of 2 pixels and the optical axis on the pixel (4, 2).
sensor_msgs::msg::CameraInfo makeCameraInfo()
{
  sensor_msgs::msg::CameraInfo info;
  info.k = {2.0, 0.0, 4.0, 0.0, 2.0, 2.0, 0.0, 0.0, 1.0};
  return info;
}

std::vector<Eigen::Vector3f> pointsOf(const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::vector<Eigen::Vector3f> points;
  for (sensor_msgs::PointCloud2ConstIterator<float> it{cloud, "x"}; it != it.end(); ++it) {
    points.emplace_back(it[0], it[1], it[2]);
  }
  return points;
}

}  // namespace

TEST(DepthProjection, ProjectsThePixelsOfTheStep)
{
  const auto cloud = projectDepth(makeWall("32FC1", 2.0F), makeCameraInfo(), 2, {});
  const auto points = pointsOf(*cloud);

  EXPECT_EQ(cloud->header.frame_id, "camera");
  ASSERT_EQ(points.size(), 12U);  // 4 columns by 3 rows
  EXPECT_TRUE(points.front().isApprox(Eigen::Vector3f{-4.0F, -2.0F, 2.0F}));
  EXPECT_TRUE(points.back().isApprox(Eigen::Vector3f{2.0F, 2.0F, 2.0F}));
}

TEST(DepthProjection, ReadsMillimetres)
{
  const auto cloud =
    projectDepth(makeWall("16UC1", std::uint16_t{1500}), makeCameraInfo(), 1, {});
  const auto points = pointsOf(*cloud);

  ASSERT_EQ(points.size(), 48U);
  EXPECT_FLOAT_EQ(points.front().z(), 1.5F);
}

TEST(DepthProjection, SkipsPixelsWithoutDepth)
{
  const auto info = makeCameraInfo();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();

  EXPECT_EQ(projectDepth(makeWall("32FC1", nan), info, 1, {})->width, 0U);
  EXPECT_EQ(projectDepth(makeWall("32FC1", infinity), info, 1, {})->width, 0U);
  EXPECT_EQ(projectDepth(makeWall("16UC1", std::uint16_t{0}), info, 1, {})->width, 0U);
}

TEST(DepthProjection, RemovesPointsInsideABox)
{
  // The box is a unit cube centered on the wall point (2, 2, 2).
  Eigen::Isometry3f boxFromCamera{Eigen::Translation3f{-2.0F, -2.0F, -2.0F}};
  const std::vector<PlacedBox> boxes{
    {boxFromCamera, {Eigen::Vector3f::Constant(-0.5F), Eigen::Vector3f::Constant(0.5F)}}};

  const auto points = pointsOf(*projectDepth(makeWall("32FC1", 2.0F), makeCameraInfo(), 1, boxes));

  EXPECT_EQ(points.size(), 47U);
  EXPECT_TRUE(
    std::ranges::none_of(
      points, [](const auto & point) {
        return point.isApprox(Eigen::Vector3f{2.0F, 2.0F, 2.0F});
      }));
}

TEST(DepthProjection, RejectsImagesItCannotRead)
{
  const auto info = makeCameraInfo();
  EXPECT_THROW((void)projectDepth(makeWall("rgb8", 2.0F), info, 1, {}), std::invalid_argument);

  auto truncated = makeWall("32FC1", 2.0F);
  truncated.data.pop_back();
  EXPECT_THROW((void)projectDepth(truncated, info, 1, {}), std::invalid_argument);
}
