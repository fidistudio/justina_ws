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

#ifndef JUSTINA_GAZE__HEAD_GEOMETRY_HPP_
#define JUSTINA_GAZE__HEAD_GEOMETRY_HPP_

#include <optional>

namespace justina_gaze
{

/// Head angles in radians: pan grows to the left, tilt grows upwards.
struct PanTilt
{
  double pan{0.0};
  double tilt{0.0};
};

/// The larger of the pan and tilt differences: the joint that takes longer.
[[nodiscard]] double maxDifference(const PanTilt & a, const PanTilt & b);

struct HeadLimits
{
  PanTilt lower;
  PanTilt upper;

  [[nodiscard]] PanTilt clamp(const PanTilt & angles) const;
};

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Angles that put target on the optical axis of the camera.
///
/// target is seen from the point where the pan and tilt axes cross, with x to
/// the front of the robot and z up. The camera sits cameraHeight above that
/// point and looks along x when both angles are 0. std::nullopt when the
/// target is above or below the head, where no pan is better than another.
[[nodiscard]] std::optional<PanTilt> lookAt(const Vector3 & target, double cameraHeight);

}  // namespace justina_gaze

#endif  // JUSTINA_GAZE__HEAD_GEOMETRY_HPP_
