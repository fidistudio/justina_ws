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

#include "justina_gazebo/velocity_limits.hpp"

#include <format>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace justina_gazebo
{

VelocityLimits::VelocityLimits(double minimum, double maximum)
: m_minimum{minimum}, m_maximum{maximum}
{
  if (m_minimum < 0.0 || m_minimum > m_maximum) {
    throw std::invalid_argument{
            std::format("velocity limits must satisfy 0 <= min <= max, got [{}, {}]", minimum,
        maximum)};
  }
}

double VelocityLimits::apply(double velocity) const
{
  if (velocity == 0.0) {
    return 0.0;
  }
  return std::copysign(std::clamp(std::abs(velocity), m_minimum, m_maximum), velocity);
}

}  // namespace justina_gazebo
