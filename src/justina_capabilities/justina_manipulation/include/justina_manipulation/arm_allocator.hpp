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

#ifndef JUSTINA_MANIPULATION__ARM_ALLOCATOR_HPP_
#define JUSTINA_MANIPULATION__ARM_ALLOCATOR_HPP_

#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "justina_manipulation/grasp_planner.hpp"
#include "justina_manipulation/named_poses.hpp"

namespace justina_manipulation
{

/// What a gripper has, to know if it is still there and to put it down.
struct HeldObject
{
  std::string id{};
  double fingerAngle;  // rad, around the object
  double opening;      // rad, to let it go
  Box box;             // in the grasping frame; it was upright when it was taken
  bool isHanging{false};  // a bag: the fingers may close completely around its handle
};

/// Knows what each gripper holds, and so which arms are free. It can be used
/// from several threads.
class ArmAllocator
{
public:
  /// The free arms that may do a Goal, best first: with Both, the one on the
  /// side of the object (y, to the left of the robot).
  [[nodiscard]] std::vector<Side> freeArms(Side asked, double y) const;

  void hold(Side side, const HeldObject & object);
  void release(Side side);

  /// Forgets the object if the fingers closed (below `closedAngle`), because it fell
  /// or somebody took it, or if they opened. Returns whether that happened. It takes
  /// five calls in a row to believe it, because the fingers shake while the arm moves. The
  /// fingers know nothing of what hangs from them.
  bool checkFingers(Side side, double fingerAngle, double closedAngle);

  /// std::nullopt if the gripper is free.
  [[nodiscard]] std::optional<HeldObject> held(Side side) const;

private:
  struct Held
  {
    HeldObject object;
    int doubts{0};  // calls in a row in which it seemed gone
  };

  mutable std::mutex m_mutex;
  std::map<Side, Held> m_held;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__ARM_ALLOCATOR_HPP_
