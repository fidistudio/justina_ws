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

#ifndef JUSTINA_EXECUTIVE__PLAN_NODES_HPP_
#define JUSTINA_EXECUTIVE__PLAN_NODES_HPP_

#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_executive/plan_compiler.hpp"

namespace justina_executive
{

/// Checks the plan of Interpret and writes its tree, for RunPlan, and its
/// summary, for Say.
///
///   <Interpret text="{order}" plan="{plan}"/>
///   <CompilePlan plan="{plan}" checks="{checks}" tree="{tree}" summary="{summary}"/>
///   <RunPlan tree="{checks}"/>
///
/// checks is another tree for RunPlan: it does not move, and fails, saying why, if
/// the knowledge base knows that the plan cannot be done.
/// FAILURE if the plan cannot be done; code and explanation mean the same as in
/// Interpret: UNSUPPORTED with what she cannot do, or PARSE_ERROR.
class CompilePlan : public BT::SyncActionNode
{
public:
  CompilePlan(
    const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const PlanCompiler & m_compiler;
};

/// Runs the tree of CompilePlan until it ends, and ends like it.
///
///   <RunPlan tree="{tree}"/>
///
/// The plan sees the global entries of the mission, those with @: {@operator}.
class RunPlan : public BT::StatefulActionNode
{
public:
  RunPlan(
    const std::string & name, const BT::NodeConfig & config, BT::BehaviorTreeFactory & factory);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  BT::BehaviorTreeFactory & m_factory;
  std::optional<BT::Tree> m_tree;  // only while it runs
};

/// Registers both in factory, which keeps references to itself and to compiler.
void registerPlanNodes(BT::BehaviorTreeFactory & factory, const PlanCompiler & compiler);

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_NODES_HPP_
