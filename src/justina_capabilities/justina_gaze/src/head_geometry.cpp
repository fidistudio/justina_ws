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

#include "justina_gaze/head_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace justina_gaze
{

namespace
{

// Closer than this to the pan axis, a small motion of the robot turns the
// head all the way around.
constexpr double kMinHorizontalDistance{0.25};

}  // namespace

double maxDifference(const PanTilt & a, const PanTilt & b)
{
  return std::max(std::abs(a.pan - b.pan), std::abs(a.tilt - b.tilt));
}

PanTilt HeadLimits::clamp(const PanTilt & angles) const
{
  return {
    .pan = std::clamp(angles.pan, lower.pan, upper.pan),
    .tilt = std::clamp(angles.tilt, lower.tilt, upper.tilt)};
}

std::optional<PanTilt> lookAt(const Vector3 & target, double cameraHeight)
{
  const double horizontal = std::hypot(target.x, target.y);
  const double distance = std::hypot(horizontal, target.z);
  if (horizontal < kMinHorizontalDistance || distance <= std::abs(cameraHeight)) {
    return std::nullopt;
  }
  // The optical axis passes cameraHeight above the tilt axis, so the head
  // tilts a little less than the direction of the target.
  return PanTilt{
    .pan = std::atan2(target.y, target.x),
    .tilt = std::atan2(target.z, horizontal) - std::asin(cameraHeight / distance)};
}

}  // namespace justina_gaze
