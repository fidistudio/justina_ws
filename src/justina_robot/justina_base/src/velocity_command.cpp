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

#include "justina_base/velocity_command.hpp"

#include <stdexcept>

namespace justina_base
{

VelocityCommand::VelocityCommand(VelocityLimits linear, VelocityLimits angular, Time timeout)
: m_linearLimits{linear}, m_angularLimits{angular}, m_timeout{timeout}
{
  if (m_timeout <= Time::zero()) {
    throw std::invalid_argument{"timeout must be positive"};
  }
}

void VelocityCommand::store(const BaseVelocity & velocity, Time now)
{
  m_command = Command{
    {m_linearLimits.apply(velocity.x), m_linearLimits.apply(velocity.y),
      m_angularLimits.apply(velocity.yaw)},
    now};
}

BaseVelocity VelocityCommand::at(Time now) const
{
  if (!m_command || isTooOld(now - m_command->receivedAt)) {
    return {};
  }
  return m_command->velocity;
}

}  // namespace justina_base
