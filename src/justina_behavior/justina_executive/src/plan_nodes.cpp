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

#include "justina_executive/plan_nodes.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <variant>

#include "justina_executive/plan_narrator.hpp"
#include "justina_interfaces/action/interpret.hpp"
#include "rclcpp/logging.hpp"

namespace justina_executive
{

namespace
{

using InterpretResult = justina_interfaces::action::Interpret::Result;

[[nodiscard]] rclcpp::Logger logger()
{
  return rclcpp::get_logger("executive.plan");
}

}  // namespace

CompilePlan::CompilePlan(
  const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler)
: BT::SyncActionNode(name, config),
  m_compiler{compiler}
{
}

BT::PortsList CompilePlan::providedPorts()
{
  return {
    BT::InputPort<Plan>("plan", "From Interpret"),
    BT::OutputPort<std::string>("checks", "For RunPlan, before asking if the plan is right"),
    BT::OutputPort<std::string>("tree", "For RunPlan"),
    BT::OutputPort<std::string>("summary", "The plan in words, for Say"),
    BT::OutputPort<std::uint8_t>("code", "Interpret result code: 1 UNSUPPORTED, 3 PARSE_ERROR"),
    BT::OutputPort<std::string>("explanation", "What she cannot do"),
  };
}

BT::NodeStatus CompilePlan::tick()
{
  const auto written = getInput<Plan>("plan");
  if (!written) {
    throw BT::RuntimeError{"CompilePlan: ", written.error()};
  }
  const auto plan = withoutRepeatedSearches(*written, m_compiler.catalog());
  const auto compiled = m_compiler.compile(plan);
  if (const auto * error = std::get_if<PlanError>(&compiled)) {
    std::string reason = error->reason;
    std::ranges::replace(reason, '_', ' ');
    RCLCPP_WARN(logger(), "the plan cannot be done: %s", reason.c_str());
    const bool isImpossible = error->kind == PlanError::Kind::Impossible;
    setOutput("code", isImpossible ? InterpretResult::UNSUPPORTED : InterpretResult::PARSE_ERROR);
    setOutput("explanation", reason);
    return BT::NodeStatus::FAILURE;
  }
  const auto summary = narratePlan(plan, m_compiler.catalog());
  RCLCPP_INFO(logger(), "plan: %s", summary.c_str());
  const auto & trees = std::get<CompiledPlan>(compiled);
  setOutput("checks", trees.checks);
  setOutput("tree", trees.plan);
  setOutput("summary", summary);
  return BT::NodeStatus::SUCCESS;
}

RunPlan::RunPlan(
  const std::string & name, const BT::NodeConfig & config, BT::BehaviorTreeFactory & factory)
: BT::StatefulActionNode(name, config),
  m_factory{factory}
{
}

BT::PortsList RunPlan::providedPorts()
{
  return {BT::InputPort<std::string>("tree", "XML from CompilePlan")};
}

BT::NodeStatus RunPlan::onStart()
{
  const auto xml = getInput<std::string>("tree");
  if (!xml) {
    throw BT::RuntimeError{"RunPlan: ", xml.error()};
  }
  // Its parent is the mission, so {@operator} means the same in both.
  m_tree = m_factory.createTreeFromText(*xml, BT::Blackboard::create(config().blackboard));
  return onRunning();
}

BT::NodeStatus RunPlan::onRunning()
{
  const auto status = m_tree->tickOnce();
  if (status != BT::NodeStatus::RUNNING) {
    m_tree.reset();
  }
  return status;
}

void RunPlan::onHalted()
{
  m_tree->haltTree();
  m_tree.reset();
}

void registerPlanNodes(BT::BehaviorTreeFactory & factory, const PlanCompiler & compiler)
{
  factory.registerNodeType<CompilePlan>("CompilePlan", std::cref(compiler));
  factory.registerNodeType<RunPlan>("RunPlan", std::ref(factory));
}

}  // namespace justina_executive
