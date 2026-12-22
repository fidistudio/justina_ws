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

#include "justina_perception/depth_projection.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace justina_perception
{

namespace
{

/// `Depth` is the type of a pixel and `metresPerUnit` its scale.
template<typename Depth>
[[nodiscard]] std::vector<Eigen::Vector3f> project(
  const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & cameraInfo,
  float metresPerUnit, unsigned int pixelStep, const std::vector<PlacedBox> & boxes)
{
  if (image.step < image.width * sizeof(Depth) ||
    image.data.size() < static_cast<std::size_t>(image.step) * image.height)
  {
    throw std::invalid_argument{"the depth image has less data than its size says"};
  }
  const auto fx = static_cast<float>(cameraInfo.k[0]);
  const auto cx = static_cast<float>(cameraInfo.k[2]);
  const auto fy = static_cast<float>(cameraInfo.k[4]);
  const auto cy = static_cast<float>(cameraInfo.k[5]);

  std::vector<Eigen::Vector3f> points;
  points.reserve((image.height / pixelStep + 1) * (image.width / pixelStep + 1));
  for (unsigned int v = 0; v < image.height; v += pixelStep) {
    const std::uint8_t * const row = image.data.data() + static_cast<std::size_t>(v) * image.step;
    for (unsigned int u = 0; u < image.width; u += pixelStep) {
      Depth depth;
      std::memcpy(&depth, row + u * sizeof(Depth), sizeof(Depth));
      const float z = static_cast<float>(depth) * metresPerUnit;
      if (!std::isfinite(z) || z <= 0.0F) {
        continue;
      }
      const Eigen::Vector3f point{
        (static_cast<float>(u) - cx) * z / fx, (static_cast<float>(v) - cy) * z / fy, z};
      const bool isInBody = std::ranges::any_of(
        boxes, [&point](const PlacedBox & placed) {
          return placed.box.contains(placed.boxFromCamera * point);
        });
      if (!isInBody) {
        points.push_back(point);
      }
    }
  }
  return points;
}

}  // namespace

std::unique_ptr<sensor_msgs::msg::PointCloud2> projectDepth(
  const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & cameraInfo,
  unsigned int pixelStep, const std::vector<PlacedBox> & boxes)
{
  namespace encodings = sensor_msgs::image_encodings;

  std::vector<Eigen::Vector3f> points;
  if (image.encoding == encodings::TYPE_32FC1) {
    points = project<float>(image, cameraInfo, 1.0F, pixelStep, boxes);
  } else if (image.encoding == encodings::TYPE_16UC1 || image.encoding == encodings::MONO16) {
    points = project<std::uint16_t>(image, cameraInfo, 0.001F, pixelStep, boxes);
  } else {
    throw std::invalid_argument{"unknown depth encoding: " + image.encoding};
  }

  auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
  cloud->header = image.header;
  cloud->is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier{*cloud};
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> output{*cloud, "x"};
  for (const auto & point : points) {
    std::ranges::copy(point, &*output);
    ++output;
  }
  return cloud;
}

}  // namespace justina_perception
