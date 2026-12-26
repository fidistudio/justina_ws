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

#include "justina_manipulation/grasp_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>

namespace justina_manipulation
{

namespace
{

using Eigen::AngleAxisd;
using Eigen::Vector3d;

// Shape of the gripper, measured on its meshes, in metres.
constexpr double kMaxWidth{0.12};     // of the object between the fingers
constexpr double kClearance{0.025};   // between each finger and the object, open
constexpr double kReachIn{0.045};     // how far the fingers go past the near side
constexpr double kGraspDepth{0.02};   // from the grasping frame to where they hold
constexpr double kTipLength{0.025};   // of the fingers past where they hold
constexpr double kHandHalfHeight{0.05};
constexpr double kHighestHold{0.07};  // over the surface, from the front
constexpr double kMargin{0.005};      // to the surface under the object

// What stands higher than this is taken from the front.
constexpr double kTallHeight{0.08};

/// The angle of the fingers when they touch an object of that width. They
/// are curved; between 4 and 9 cm this line is off by 1 mm.
[[nodiscard]] double fingerAngle(double width)
{
  return (0.5 * width - 0.008) / 0.112;
}

/// Size of the box along a horizontal direction.
[[nodiscard]] double extentAlong(const Box & box, const Vector3d & direction)
{
  const Vector3d inBox = box.pose.linear().transpose() * direction;
  return inBox.cwiseAbs().dot(box.size);
}

/// The grasp that holds the object at that point. The gripper advances along
/// its -z axis and closes along y.
[[nodiscard]] std::optional<Grasp> makeGrasp(
  const Box & object, const Vector3d & point, const Vector3d & approach, const Vector3d & closing)
{
  const double width = extentAlong(object, closing);
  if (width > kMaxWidth) {
    return std::nullopt;
  }
  Grasp grasp{
    .frame = Eigen::Isometry3d::Identity(), .approach = approach,
    .opening = fingerAngle(width + 2.0 * kClearance)};
  grasp.frame.linear().col(0) = approach.cross(closing);
  grasp.frame.linear().col(1) = closing;
  grasp.frame.linear().col(2) = -approach;
  grasp.frame.translation() = point - kGraspDepth * approach;
  return grasp;
}

void addFrontGrasps(const Box & object, const Vector3d & shoulder, std::vector<Grasp> & grasps)
{
  const Vector3d center = object.pose.translation();
  const double bottom = center.z() - 0.5 * object.size.z();
  const double top = center.z() + 0.5 * object.size.z();
  // Low, so what is tall passes over the table on the way back.
  const double height = std::max(
    std::min(center.z(), bottom + kHighestHold), bottom + kHandHalfHeight + kMargin);
  if (height > top - kMargin) {
    return;  // the hand would hit the surface
  }

  const double straight = std::atan2(center.y() - shoulder.y(), center.x() - shoulder.x());
  for (const double turn : {0.0, 0.3, -0.3, 0.6, -0.6}) {
    const Vector3d level{std::cos(straight + turn), std::sin(straight + turn), 0.0};
    const Vector3d left = Vector3d::UnitZ().cross(level);
    const double depth = extentAlong(object, level);
    // Up to where the fingers reach; the middle of the object if they can.
    const double inside = std::min(0.0, kReachIn - 0.5 * depth);
    const Vector3d point = Vector3d{center.x(), center.y(), height} + inside * level;
    for (const double pitch : {0.0, 0.3, 0.6}) {
      const AngleAxisd tilt{pitch, left};
      const Vector3d approach = tilt * level;
      // Not with the hand upside down (-left): the wrist almost never gets there.
      if (const auto grasp = makeGrasp(object, point, approach, left)) {
        grasps.push_back(*grasp);
      }
    }
  }
}

void addTopGrasps(const Box & object, std::vector<Grasp> & grasps)
{
  const Vector3d center = object.pose.translation();
  const double bottom = center.z() - 0.5 * object.size.z();
  const double top = center.z() + 0.5 * object.size.z();
  const double height = std::max({center.z(), top - kReachIn, bottom + kTipLength + kMargin});
  const Vector3d point{center.x(), center.y(), height};

  std::array<Vector3d, 4> directions;
  for (std::size_t i = 0; i < directions.size(); ++i) {
    const double turn = static_cast<double>(i) * M_PI_4;
    directions[i] = object.pose.linear() * Vector3d{std::cos(turn), std::sin(turn), 0.0};
  }
  // Closing on the narrow side first.
  std::ranges::stable_sort(
    directions, {},
    [&object](const Vector3d & direction) {return extentAlong(object, direction);});
  for (const Vector3d & closing : directions) {
    for (const Vector3d & side : {closing, Vector3d{-closing}}) {
      if (const auto grasp = makeGrasp(object, point, -Vector3d::UnitZ(), side)) {
        grasps.push_back(*grasp);
      }
    }
  }
}

}  // namespace

std::vector<Grasp> planGrasps(const Box & object, const Vector3d & shoulder)
{
  std::vector<Grasp> grasps;
  if (object.size.z() > kTallHeight) {
    addFrontGrasps(object, shoulder, grasps);
    addTopGrasps(object, grasps);
  } else {
    addTopGrasps(object, grasps);
    addFrontGrasps(object, shoulder, grasps);
  }
  return grasps;
}

}  // namespace justina_manipulation
