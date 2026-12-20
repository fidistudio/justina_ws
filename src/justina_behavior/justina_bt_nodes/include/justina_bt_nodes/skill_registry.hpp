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


#ifndef JUSTINA_BT_NODES__SKILL_REGISTRY_HPP_
#define JUSTINA_BT_NODES__SKILL_REGISTRY_HPP_

#include <chrono>
#include <functional>
#include <map>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_lifecycle_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

/// Skill name (as the Tasks know it, e.g. "say") -> its lifecycle node (/hri/say).
using SkillNodes = std::map<std::string, std::string, std::less<>>;

/// Known state of every Skill, and the one place that moves them.
///
/// The executive creates it and the BT nodes share it by reference. Only the
/// thread that ticks the tree uses it, so it takes no locks.
class SkillRegistry
{
public:
  SkillRegistry(rclcpp::Node & node, const SkillNodes & skills, std::chrono::seconds timeout);

  [[nodiscard]] bool contains(std::string_view skill) const;

  /// Moves skill towards target. Idempotent: call it on every tick until it
  /// returns Done or Failed. Throws std::out_of_range for an unknown skill.
  [[nodiscard]] RequestStatus request(std::string_view skill, SkillState target);

private:
  std::map<std::string, SkillLifecycleClient, std::less<>> m_clients;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__SKILL_REGISTRY_HPP_
