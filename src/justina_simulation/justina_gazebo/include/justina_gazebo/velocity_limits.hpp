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

#ifndef JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_
#define JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_

#include <algorithm>
#include <cmath>

namespace justina_gazebo
{

/// Magnitude range of one velocity axis, as enforced by the Robotino driver.
struct VelocityLimits
{
  double min;
  double max;

  /// Zero stays zero; any other value is brought into [min, max], keeping its sign.
  [[nodiscard]] double apply(double velocity) const
  {
    if (velocity == 0.0) {
      return 0.0;
    }
    return std::copysign(std::clamp(std::abs(velocity), min, max), velocity);
  }
};

}  // namespace justina_gazebo

#endif  // JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_
