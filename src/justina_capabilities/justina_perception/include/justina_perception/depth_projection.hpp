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

#ifndef JUSTINA_PERCEPTION__DEPTH_PROJECTION_HPP_
#define JUSTINA_PERCEPTION__DEPTH_PROJECTION_HPP_

#include <Eigen/Geometry>

#include <memory>
#include <vector>

#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace justina_perception
{

/// A box in its own frame, and how to take a point of the camera there.
struct PlacedBox
{
  Eigen::Isometry3f boxFromCamera;
  Eigen::AlignedBox3f box;
};

/// Projects one of every `pixelStep` pixels per row and per column to 3D, and
/// leaves out the pixels without depth and the points inside any of `boxes`.
///
/// The cloud (x, y, z) keeps the header of the image, whose frame must be the
/// optical one. Accepts depth in metres (32FC1) and in millimetres (16UC1);
/// throws std::invalid_argument with any other encoding.
[[nodiscard]] std::unique_ptr<sensor_msgs::msg::PointCloud2> projectDepth(
  const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & cameraInfo,
  unsigned int pixelStep, const std::vector<PlacedBox> & boxes);

}  // namespace justina_perception

#endif  // JUSTINA_PERCEPTION__DEPTH_PROJECTION_HPP_
