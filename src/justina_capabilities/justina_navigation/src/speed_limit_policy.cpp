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

#include "justina_navigation/speed_limit_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace justina_navigation
{

namespace
{

[[nodiscard]] bool isValidPercent(double percent)
{
  return percent > 0.0 && percent <= 100.0;
}

}  // namespace

SpeedLimitPolicy::SpeedLimitPolicy(
  std::vector<double> torsoHeights, std::vector<double> speedPercents,
  double carryingPercent)
: m_torsoHeights{std::move(torsoHeights)},
  m_speedPercents{std::move(speedPercents)},
  m_carryingFactor{carryingPercent / 100.0}
{
  if (m_torsoHeights.empty() || m_torsoHeights.size() != m_speedPercents.size()) {
    throw std::invalid_argument{
            "torso_height_points and speed_percent_points must have the same, non-zero size"};
  }
  if (std::ranges::adjacent_find(m_torsoHeights, std::ranges::greater_equal{}) !=
    m_torsoHeights.end())
  {
    throw std::invalid_argument{"torso_height_points must grow strictly"};
  }
  if (!std::ranges::all_of(m_speedPercents, isValidPercent) || !isValidPercent(carryingPercent)) {
    throw std::invalid_argument{"every speed percentage must be in (0, 100]"};
  }
}

double SpeedLimitPolicy::speedPercent(double torsoHeight, bool isCarrying) const
{
  const double percent = interpolate(torsoHeight);
  return isCarrying ? percent * m_carryingFactor : percent;
}

double SpeedLimitPolicy::interpolate(double torsoHeight) const
{
  // First point strictly above the height; the segment ends there.
  const auto upper = std::ranges::upper_bound(m_torsoHeights, torsoHeight);
  if (upper == m_torsoHeights.begin()) {
    return m_speedPercents.front();
  }
  if (upper == m_torsoHeights.end()) {
    return m_speedPercents.back();
  }

  const auto index = static_cast<std::size_t>(std::distance(m_torsoHeights.begin(), upper));
  const double h0 = m_torsoHeights[index - 1];
  const double h1 = m_torsoHeights[index];
  const double fraction = (torsoHeight - h0) / (h1 - h0);
  return std::lerp(m_speedPercents[index - 1], m_speedPercents[index], fraction);
}

}  // namespace justina_navigation
