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


#include "justina_executive/mission_runner.hpp"

#include <utility>

#include "justina_bt_nodes/register_nodes.hpp"
#include "justina_executive/plan_nodes.hpp"

namespace justina_executive
{

MissionRunner::MissionRunner(
  rclcpp::Node & node, justina_bt_nodes::SkillRegistry & registry, TaskCatalog catalog,
  std::filesystem::path tasksTree, unsigned grootPort)
: m_node{node},
  m_registry{registry},
  m_catalog{std::move(catalog)},
  m_compiler{m_catalog, std::move(tasksTree)},
  m_grootPort{grootPort}
{
}

void MissionRunner::load(const std::filesystem::path & treeFile)
{
  // The ROS BT nodes keep a shared_ptr to the node, which only exists once
  // the node is fully built; so the nodes are registered with the first tree.
  if (!m_hasRegisteredNodes) {
    justina_bt_nodes::registerNodes(m_factory, m_node.shared_from_this(), m_registry);
    registerPlanNodes(m_factory, m_compiler);
    m_hasRegisteredNodes = true;
  }

  auto tree = m_trees.find(treeFile);
  if (tree == m_trees.end()) {
    tree = m_trees.emplace(treeFile, m_factory.createTreeFromFile(treeFile)).first;
    const auto blackboard = tree->second.rootBlackboard();
    blackboard->set("task_schema", m_catalog.toJsonSchema());
    setInterruptionEntries(*blackboard);
  }

  m_groot.reset();
  m_tree = &tree->second;
  if (m_grootPort != 0) {
    m_groot = std::make_unique<BT::Groot2Publisher>(*m_tree, m_grootPort);
  }
}

BT::NodeStatus MissionRunner::tickOnce()
{
  return m_tree->tickOnce();
}

void MissionRunner::halt()
{
  if (m_tree != nullptr) {
    m_tree->haltTree();
  }
}

}  // namespace justina_executive
