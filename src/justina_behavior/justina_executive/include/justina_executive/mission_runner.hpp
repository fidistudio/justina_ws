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


#ifndef JUSTINA_EXECUTIVE__MISSION_RUNNER_HPP_
#define JUSTINA_EXECUTIVE__MISSION_RUNNER_HPP_

#include <filesystem>
#include <map>
#include <memory>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/task_catalog.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_executive
{

/// Owner of the behavior trees of the missions. Wraps BehaviorTree.CPP so
/// that the rest of the executive does not depend on its API.
///
/// Each mission's tree is built the first time it runs and kept: running it
/// again reuses its nodes and their ROS action clients instead of parsing
/// the XML and creating the clients again. Restart the executive after
/// editing a mission's XML.
class MissionRunner
{
public:
  /// The schema of catalog is {task_schema} on the blackboard of every mission,
  /// for Interpret; tasksTree is the file with the trees of its Tasks, for
  /// CompilePlan. grootPort 0 turns the Groot2 monitor off.
  MissionRunner(
    rclcpp::Node & node, justina_bt_nodes::SkillRegistry & registry, TaskCatalog catalog,
    std::filesystem::path tasksTree, unsigned grootPort);

  /// Makes the tree of treeFile the current one, building it the first time.
  /// Throws BT::RuntimeError if the XML is malformed or uses an unknown node.
  void load(const std::filesystem::path & treeFile);

  /// One tick of the current tree; call load() first. Never blocks: every
  /// node of the tree is asynchronous.
  [[nodiscard]] BT::NodeStatus tickOnce();

  /// Halts every running node; the tree stays loaded.
  void halt();

private:
  rclcpp::Node & m_node;
  justina_bt_nodes::SkillRegistry & m_registry;
  TaskCatalog m_catalog;
  PlanCompiler m_compiler;  // after m_catalog: it keeps a reference
  unsigned m_grootPort;
  BT::BehaviorTreeFactory m_factory;
  bool m_hasRegisteredNodes{false};
  std::map<std::filesystem::path, BT::Tree> m_trees;
  BT::Tree * m_tree{nullptr};  // the current one, in m_trees
  std::unique_ptr<BT::Groot2Publisher> m_groot;  // after m_trees: destroyed first
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__MISSION_RUNNER_HPP_
