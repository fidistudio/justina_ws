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
/// plan comes back without the searches that it repeated, so that {@step}, the Task that
/// is running, counts the same Tasks.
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

/// CompilePlan for an order that somebody interrupted: puts the change in it and writes the
/// tree of what is left. Without patch, it is what is left of the same order.
///
///   <Interpret mode="amend" text="{said}" current_plan="{plan}" patch="{patch}"/>
///   <AmendPlan plan="{plan}" patch="{patch}" checks="{checks}" tree="{tree}"
///              summary="{summary}" leftover="{leftover}" leftover_place="{leftover_place}"/>
///
/// summary is the whole order, with the change. leftover is what she holds and the order
/// does not want any more, and leftover_place where she took it from; empty if nothing.
/// Without patch, plan is still right for tree, so somebody may interrupt it again.
class AmendPlan : public BT::SyncActionNode
{
public:
  AmendPlan(
    const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const PlanCompiler & m_compiler;
};

/// AmendPlan for several orders: pending is what is left of them, for ScheduleOrders, with the
/// change or without it. amended is all of them, and checks and summary are only for the one
/// that changed. It fails with code 6 if the change may be for several orders.
class AmendOrders : public BT::SyncActionNode
{
public:
  AmendOrders(
    const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const PlanCompiler & m_compiler;
};

/// Puts an order with those that she already has, to do them together.
class AddOrder : public BT::SyncActionNode
{
public:
  AddOrder(
    const std::string & name, const BT::NodeConfig & config, const TaskCatalog & catalog);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const TaskCatalog & m_catalog;
};

/// Says where a Task goes, to ask the knowledge base: from and to are empty if nobody said
/// it, and object is then what she has to look for. It fails after the last Task.
class ReadTask : public BT::SyncActionNode
{
public:
  ReadTask(
    const std::string & name, const BT::NodeConfig & config, const TaskCatalog & catalog);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const TaskCatalog & m_catalog;
};

/// Keeps the two ends of the Task index, for ScheduleOrders.
class AddRoute : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

/// Chooses in which order she does what is left of several orders (schedule), and writes the
/// tree that does it while there is time.
class ScheduleOrders : public BT::SyncActionNode
{
public:
  ScheduleOrders(
    const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  const PlanCompiler & m_compiler;
};

/// Takes the first of the reports that she keeps for the end, "template_key>content|" each
/// one. It fails if there is none.
class NextReport : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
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

/// Creates the entries that the Tasks share, for a mission that does not set them:
///
///   {@step}         the Task that is running, from 0 (CompilePlan)
///   {@taken}        what she took and from where (TakeObject)
///   {@guided}       who comes with her (GuidePerson)
///   {@is_handling}  the arm is over a table: do not stop now (TakeObject, LeaveObject)
///   {@is_together}  several orders are one plan (TakeOrdersTogether)
///   {@done}         the Tasks that are over, with several orders (ScheduleOrders)
///   {@lost}         the orders that she left (ScheduleOrders)
///   {@reports}      what she says when she comes back from them, for NextReport
void setPlanEntries(BT::Blackboard & blackboard);

/// Registers them in factory, which keeps references to itself and to compiler.
void registerPlanNodes(BT::BehaviorTreeFactory & factory, const PlanCompiler & compiler);

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_NODES_HPP_
