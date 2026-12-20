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

#include <stdexcept>
#include <string>
#include <tuple>

namespace justina_bt_nodes
{

SkillRegistry::SkillRegistry(
  rclcpp::Node & node, const SkillNodes & skills, std::chrono::seconds timeout)
{
  for (const auto & [skill, lifecycleNode] : skills) {
    m_clients.emplace(
      std::piecewise_construct, std::forward_as_tuple(skill),
      std::forward_as_tuple(node, lifecycleNode, timeout));
  }
}

bool SkillRegistry::contains(std::string_view skill) const
{
  return m_clients.contains(skill);
}

RequestStatus SkillRegistry::request(std::string_view skill, SkillState target)
{
  const auto client = m_clients.find(skill);
  if (client == m_clients.end()) {
    throw std::out_of_range{"unknown skill '" + std::string{skill} + "'"};
  }
  return client->second.reach(target);
}

}  // namespace justina_bt_nodes
