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

#include "justina_manipulation/arm_allocator.hpp"

#include <initializer_list>

namespace justina_manipulation
{

namespace
{

constexpr double kMaxOpening{0.1};  // rad that the fingers may open with the object there
constexpr int kMaxDoubts{5};

}  // namespace

std::vector<Side> ArmAllocator::freeArms(Side asked, double y) const
{
  const Side nearest = y >= 0.0 ? Side::Left : Side::Right;
  const Side farthest = y >= 0.0 ? Side::Right : Side::Left;

  const std::scoped_lock lock{m_mutex};
  std::vector<Side> arms;
  for (const Side side : {nearest, farthest}) {
    if ((asked == Side::Both || asked == side) && !m_held.contains(side)) {
      arms.push_back(side);
    }
  }
  return arms;
}

void ArmAllocator::hold(Side side, const HeldObject & object)
{
  const std::scoped_lock lock{m_mutex};
  m_held.insert_or_assign(side, Held{.object = object});
}

void ArmAllocator::release(Side side)
{
  const std::scoped_lock lock{m_mutex};
  m_held.erase(side);
}

bool ArmAllocator::checkFingers(Side side, double fingerAngle, double closedAngle)
{
  const std::scoped_lock lock{m_mutex};
  const auto held = m_held.find(side);
  if (held == m_held.end()) {
    return false;
  }
  // They keep pressing, so they may close a bit more while it settles.
  auto & [object, doubts] = held->second;
  if (object.isHanging ||
    (fingerAngle > closedAngle && fingerAngle < object.fingerAngle + kMaxOpening))
  {
    doubts = 0;
    return false;
  }
  if (++doubts < kMaxDoubts) {
    return false;
  }
  m_held.erase(held);
  return true;
}

std::optional<HeldObject> ArmAllocator::held(Side side) const
{
  const std::scoped_lock lock{m_mutex};
  const auto held = m_held.find(side);
  return held == m_held.end() ? std::nullopt : std::optional{held->second.object};
}

}  // namespace justina_manipulation
