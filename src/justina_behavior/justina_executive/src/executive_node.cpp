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


#include "justina_executive/executive_node.hpp"

#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "ament_index_cpp/get_package_share_path.hpp"
#include "justina_executive/task_catalog.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace justina_executive
{

namespace
{

constexpr std::string_view kSkillsPrefix{"skills."};
constexpr std::string_view kNodeSuffix{".node"};

/// skills.<name>.node, .vram_mb and .model of every Skill, and its keep
/// in the chosen profile: profiles.<profile>.<name>, cold if missing. The
/// names are not known in advance, so they come from the parameter file.
[[nodiscard]] justina_bt_nodes::SkillConfigs declareSkills(rclcpp::Node & node)
{
  const auto profile = node.declare_parameter<std::string>("profile", "default");
  const std::string profilePrefix = "profiles." + profile + ".";
  bool isProfileKnown = false;
  justina_bt_nodes::SkillConfigs skills;

  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [parameter, value] : overrides) {
    isProfileKnown = isProfileKnown || parameter.starts_with(profilePrefix);
    if (!parameter.starts_with(kSkillsPrefix) || !parameter.ends_with(kNodeSuffix)) {
      continue;
    }
    const std::string skill = parameter.substr(
      kSkillsPrefix.size(), parameter.size() - kSkillsPrefix.size() - kNodeSuffix.size());
    const auto keepName = node.declare_parameter<std::string>(profilePrefix + skill, "cold");
    const auto keep = justina_bt_nodes::keepFromString(keepName);
    if (!keep) {
      throw std::invalid_argument{
              profilePrefix + skill + " must be hot, warm or cold, not '" + keepName + "'"};
    }
    justina_bt_nodes::SkillConfig config;
    config.lifecycleNode = node.declare_parameter<std::string>(parameter);
    config.keep = *keep;
    config.vramMb = static_cast<int>(
      node.declare_parameter<int>(std::string{kSkillsPrefix} + skill + ".vram_mb", 0));
    config.model =
      node.declare_parameter<std::string>(std::string{kSkillsPrefix} + skill + ".model", "");
    skills.emplace(skill, std::move(config));
    RCLCPP_INFO(node.get_logger(), "skill %s: keep %s", skill.c_str(), keepName.c_str());
  }

  if (!isProfileKnown) {
    throw std::invalid_argument{"no profiles." + profile + ".<skill> parameters"};
  }
  if (skills.empty()) {
    RCLCPP_WARN(node.get_logger(), "no skills.<name>.node parameters: no Skill can be prepared");
  }
  return skills;
}

[[nodiscard]] std::filesystem::path declareMissionsDir(rclcpp::Node & node)
{
  const auto dir = node.declare_parameter<std::string>("missions_dir", "");
  if (!dir.empty()) {
    return dir;
  }
  return ament_index_cpp::get_package_share_path("justina_executive") / "trees" / "missions";
}

[[nodiscard]] TaskCatalog declareTaskCatalog(rclcpp::Node & node)
{
  const auto file = node.declare_parameter<std::string>("tasks_file", "");
  if (!file.empty()) {
    return TaskCatalog::fromYaml(file);
  }
  return TaskCatalog::fromYaml(
    ament_index_cpp::get_package_share_path("justina_executive") / "config" / "tasks.yaml");
}

}  // namespace

ExecutiveNode::ExecutiveNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("executive", options),
  m_registry{*this, declareSkills(*this),
    static_cast<int>(declare_parameter<int>("vram_budget_mb", 7000)),
    std::chrono::seconds{declare_parameter<int>("transition_timeout_s", 60)}},
  m_missionsDir{declareMissionsDir(*this)},
  m_runner{*this, m_registry, declareTaskCatalog(*this), m_missionsDir.parent_path() / "tasks.xml",
    static_cast<unsigned>(declare_parameter<int>("groot_port", 1667))},
  m_missionServer{*this, m_runner, m_missionsDir},
  m_timer{create_wall_timer(
      std::chrono::milliseconds {declare_parameter<int>("tick_period_ms", 50)},
      [this] {
        m_missionServer.tick();
        if (!m_missionServer.isRunning()) {
          m_registry.applyProfile();
        }
      })}
{
}

}  // namespace justina_executive

RCLCPP_COMPONENTS_REGISTER_NODE(justina_executive::ExecutiveNode)
