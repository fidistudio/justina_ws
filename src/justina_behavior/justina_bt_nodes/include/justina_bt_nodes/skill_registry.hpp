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
#include <optional>
#include <string>
#include <string_view>

#include "justina_bt_nodes/skill_lifecycle_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

/// What a Skill keeps loaded while no Task needs it (the test's profile):
/// hot stays Active, warm stays Inactive (model loaded) and cold goes back to
/// Unconfigured (model freed).
enum class Keep { Hot, Warm, Cold };

/// "hot", "warm" or "cold".
[[nodiscard]] std::optional<Keep> keepFromString(std::string_view text);

/// One Skill as the executive's parameters describe it.
struct SkillConfig
{
  std::string lifecycleNode;  // e.g. /hri/say
  Keep keep{Keep::Cold};
  int vramMb{0};              // what its model takes while loaded; 0 if on the CPU
  std::string model{};        // same name = same model, loaded once; empty = its own
};

/// Skill name (as the Tasks know it, e.g. "say") -> its configuration.
using SkillConfigs = std::map<std::string, SkillConfig, std::less<>>;

/// Known state of every Skill, and the one place that moves them.
///
/// Applies the hot/warm/cold policy of the current profile and keeps the
/// loaded models within the VRAM budget: before loading a Skill that does not
/// fit, it unloads (cleanup) Inactive Skills that are not hot.
///
/// The executive creates it and the BT nodes share it by reference. Only the
/// thread that ticks the tree uses it, so it takes no locks.
class SkillRegistry
{
public:
  SkillRegistry(
    rclcpp::Node & node, const SkillConfigs & skills, int vramBudgetMb,
    std::chrono::seconds timeout);

  [[nodiscard]] bool contains(std::string_view skill) const;

  /// Moves skill towards target. A hot Skill is never lowered: any target
  /// means Active. Idempotent: call it on every tick until it returns Done or
  /// Failed. Throws std::out_of_range for an unknown skill.
  [[nodiscard]] RequestStatus request(std::string_view skill, SkillState target);

  /// request() with the state its keep asks for: what a Task calls once it no
  /// longer needs the Skill.
  [[nodiscard]] RequestStatus release(std::string_view skill);

  /// Moves every Skill towards the state its keep asks for, without unloading
  /// anything to make room: a warm Skill that does not fit stays cold. A Skill
  /// whose state is not known yet counts as loaded, so it first asks every
  /// Skill its state. The executive calls it on every tick while no mission
  /// runs.
  void applyProfile();

private:
  struct Skill
  {
    Skill(rclcpp::Node & node, SkillConfig skillConfig, std::chrono::seconds timeout);

    SkillConfig config;
    SkillLifecycleClient client;
  };

  [[nodiscard]] Skill & find(std::string_view skill);
  /// True when reaching target loads the Skill's model and no request is
  /// already doing it.
  [[nodiscard]] static bool needsLoading(const Skill & skill, SkillState target);
  /// VRAM beyond the budget with skill loaded; 0 or less if it fits. A model
  /// that several Skills share counts once.
  [[nodiscard]] int vramMbOverBudget(const Skill & skill) const;
  /// Starts unloading Inactive Skills until skill fits. False while they unload.
  [[nodiscard]] bool makeRoomFor(const Skill & skill);

  rclcpp::Logger m_logger;
  int m_vramBudgetMb;
  std::map<std::string, Skill, std::less<>> m_skills;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__SKILL_REGISTRY_HPP_
