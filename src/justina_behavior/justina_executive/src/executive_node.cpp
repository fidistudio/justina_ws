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
#include <string>

#include "ament_index_cpp/get_package_share_path.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace justina_executive
{

namespace
{

constexpr std::string_view kSkillsPrefix{"skills."};

/// skills.<name>: <lifecycle node>, from the parameter file. The names are
/// not known in advance, so every override under skills. is declared here.
[[nodiscard]] justina_bt_nodes::SkillNodes declareSkills(rclcpp::Node & node)
{
  justina_bt_nodes::SkillNodes skills;
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & override : overrides) {
    const std::string & name = override.first;
    if (name.starts_with(kSkillsPrefix)) {
      skills.emplace(name.substr(kSkillsPrefix.size()), node.declare_parameter<std::string>(name));
    }
  }
  if (skills.empty()) {
    RCLCPP_WARN(node.get_logger(), "no skills.<name> parameters: no Skill can be prepared");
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

}  // namespace

ExecutiveNode::ExecutiveNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("executive", options),
  m_registry{*this, declareSkills(*this),
    std::chrono::seconds{declare_parameter<int>("transition_timeout_s", 60)}},
  m_runner{*this, m_registry, static_cast<unsigned>(declare_parameter<int>("groot_port", 1667))},
  m_missionServer{*this, m_runner, declareMissionsDir(*this)},
  m_timer{create_wall_timer(
      std::chrono::milliseconds {declare_parameter<int>("tick_period_ms", 50)},
      [this] {m_missionServer.tick();})}
{
}

}  // namespace justina_executive

RCLCPP_COMPONENTS_REGISTER_NODE(justina_executive::ExecutiveNode)
