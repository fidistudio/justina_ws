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
#include <memory>
#include <optional>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "justina_bt_nodes/skill_registry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_executive
{

/// Owner of the behavior tree of the current mission. Wraps BehaviorTree.CPP
/// so that the rest of the executive does not depend on its API.
class MissionRunner
{
public:
  /// grootPort 0 turns the Groot2 monitor off.
  MissionRunner(
    rclcpp::Node & node, justina_bt_nodes::SkillRegistry & registry, unsigned grootPort);

  /// Builds the tree of treeFile, replacing the previous one. Throws
  /// BT::RuntimeError if the XML is malformed or uses an unknown node.
  void load(const std::filesystem::path & treeFile);

  /// One tick. Never blocks: every node of the tree is asynchronous.
  [[nodiscard]] BT::NodeStatus tickOnce();

  /// Halts every running node; the tree stays loaded.
  void halt();

private:
  rclcpp::Node & m_node;
  justina_bt_nodes::SkillRegistry & m_registry;
  unsigned m_grootPort;
  BT::BehaviorTreeFactory m_factory;
  bool m_hasRegisteredNodes{false};
  std::optional<BT::Tree> m_tree;
  std::unique_ptr<BT::Groot2Publisher> m_groot;  // after m_tree: destroyed first
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__MISSION_RUNNER_HPP_
