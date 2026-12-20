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

#ifndef JUSTINA_NAVIGATION__SPEED_LIMIT_POLICY_HPP_
#define JUSTINA_NAVIGATION__SPEED_LIMIT_POLICY_HPP_

#include <vector>

namespace justina_navigation
{

/// Maximum base speed allowed for a given torso height, so the robot never
/// drives fast with its centre of mass high.
///
/// The speed comes from a piecewise linear curve over the torso height, as a
/// percentage of the maximum speed of the Nav2 controller. Carrying an object
/// lowers it further by a constant factor.
class SpeedLimitPolicy
{
public:
  /// Throws std::invalid_argument unless both lists have the same, non-zero
  /// size, heights grow strictly and every percentage is in (0, 100].
  SpeedLimitPolicy(
    std::vector<double> torsoHeights, std::vector<double> speedPercents,
    double carryingPercent);

  /// Heights outside the curve take the speed of its closest end.
  [[nodiscard]] double speedPercent(double torsoHeight, bool isCarrying) const;

private:
  [[nodiscard]] double interpolate(double torsoHeight) const;

  std::vector<double> m_torsoHeights;
  std::vector<double> m_speedPercents;
  double m_carryingFactor;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__SPEED_LIMIT_POLICY_HPP_
