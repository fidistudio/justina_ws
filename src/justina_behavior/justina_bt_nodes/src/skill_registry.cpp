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


#include "justina_bt_nodes/skill_registry.hpp"

#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

namespace justina_bt_nodes
{

namespace
{

[[nodiscard]] SkillState stateFor(Keep keep)
{
  switch (keep) {
    case Keep::Hot:
      return SkillState::Active;
    case Keep::Warm:
      return SkillState::Inactive;
    case Keep::Cold:
      break;
  }
  return SkillState::Unconfigured;
}

[[nodiscard]] bool isLoaded(SkillState state)
{
  return state == SkillState::Inactive || state == SkillState::Active;
}

/// Loaded, on its way to be, or not known yet: its model may take VRAM.
[[nodiscard]] bool holdsVram(const SkillLifecycleClient & client)
{
  const auto target = client.target();
  return client.state() != SkillState::Unconfigured || (target && isLoaded(*target));
}

}  // namespace

std::optional<Keep> keepFromString(std::string_view text)
{
  if (text == "hot") {
    return Keep::Hot;
  }
  if (text == "warm") {
    return Keep::Warm;
  }
  if (text == "cold") {
    return Keep::Cold;
  }
  return std::nullopt;
}

SkillRegistry::Skill::Skill(
  rclcpp::Node & node, SkillConfig skillConfig, std::chrono::seconds timeout)
: config{std::move(skillConfig)},
  client{node, config.lifecycleNode, timeout}
{
  if (config.model.empty()) {
    config.model = config.lifecycleNode;
  }
}

SkillRegistry::SkillRegistry(
  rclcpp::Node & node, const SkillConfigs & skills, int vramBudgetMb,
  std::chrono::seconds timeout)
: m_logger{node.get_logger().get_child("skills")},
  m_vramBudgetMb{vramBudgetMb}
{
  for (const auto & [name, config] : skills) {
    m_skills.emplace(
      std::piecewise_construct, std::forward_as_tuple(name),
      std::forward_as_tuple(node, config, timeout));
  }
}

bool SkillRegistry::contains(std::string_view skill) const
{
  return m_skills.contains(skill);
}

RequestStatus SkillRegistry::request(std::string_view skill, SkillState target)
{
  Skill & found = find(skill);
  if (found.config.keep == Keep::Hot) {
    target = SkillState::Active;
  }
  if (needsLoading(found, target) && !makeRoomFor(found)) {
    return RequestStatus::Pending;
  }
  return found.client.reach(target);
}

RequestStatus SkillRegistry::release(std::string_view skill)
{
  return request(skill, stateFor(find(skill).config.keep));
}

void SkillRegistry::applyProfile()
{
  for (auto & [name, skill] : m_skills) {
    if (skill.client.state() == SkillState::Unknown && !skill.client.target()) {
      skill.client.refresh();  // the VRAM check needs every state first
      continue;
    }
    const SkillState target = stateFor(skill.config.keep);
    if (needsLoading(skill, target) && vramMbOverBudget(skill) > 0) {
      continue;  // stays cold until a mission frees room
    }
    std::ignore = skill.client.reach(target);
  }
}

SkillRegistry::Skill & SkillRegistry::find(std::string_view skill)
{
  const auto found = m_skills.find(skill);
  if (found == m_skills.end()) {
    throw std::out_of_range{"unknown skill '" + std::string{skill} + "'"};
  }
  return found->second;
}

bool SkillRegistry::needsLoading(const Skill & skill, SkillState target)
{
  return isLoaded(target) && !isLoaded(skill.client.state()) && skill.client.target() != target;
}

int SkillRegistry::vramMbOverBudget(const Skill & skill) const
{
  std::set<std::string_view> models;
  int used = 0;
  for (const auto & [name, other] : m_skills) {
    const bool counts = &other == &skill || holdsVram(other.client);
    if (counts && models.insert(other.config.model).second) {
      used += other.config.vramMb;
    }
  }
  return used - m_vramBudgetMb;
}

bool SkillRegistry::makeRoomFor(const Skill & skill)
{
  int overBudget = vramMbOverBudget(skill);
  if (overBudget <= 0) {
    return true;
  }
  // Inactive Skills that are not hot and that nobody is loading or
  // activating, in name order, until skill fits. Those already unloading
  // still count as loaded, so the next ticks pick the same ones again.
  bool isUnloading = false;
  for (auto & [name, other] : m_skills) {
    const auto target = other.client.target();
    const bool isIdle = !target || *target == SkillState::Unconfigured;
    if (overBudget <= 0 || other.config.model == skill.config.model ||
      other.config.keep == Keep::Hot ||
      other.config.vramMb == 0 || other.client.state() != SkillState::Inactive || !isIdle)
    {
      continue;
    }
    if (!target) {
      RCLCPP_INFO(
        m_logger, "unloading %s to make room for %s", name.c_str(),
        skill.config.lifecycleNode.c_str());
    }
    std::ignore = other.client.reach(SkillState::Unconfigured);
    overBudget -= other.config.vramMb;
    isUnloading = true;
  }
  if (!isUnloading) {
    RCLCPP_WARN(
      m_logger, "%s does not fit in the VRAM budget (%d MB) and nothing can be unloaded; "
      "loading it anyway", skill.config.lifecycleNode.c_str(), m_vramBudgetMb);
  }
  return !isUnloading;
}

}  // namespace justina_bt_nodes
