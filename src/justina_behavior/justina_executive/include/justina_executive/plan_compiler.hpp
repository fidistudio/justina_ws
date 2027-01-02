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

#ifndef JUSTINA_EXECUTIVE__PLAN_COMPILER_HPP_
#define JUSTINA_EXECUTIVE__PLAN_COMPILER_HPP_

#include <cstddef>
#include <filesystem>
#include <string>
#include <variant>
#include <vector>

#include "justina_executive/task_catalog.hpp"
#include "justina_interfaces/msg/planned_task.hpp"

namespace justina_executive
{

using Plan = std::vector<justina_interfaces::msg::PlannedTask>;

/// A Task of several orders (addOrder) that she has not finished.
struct PendingTask
{
  justina_interfaces::msg::PlannedTask task;
  std::size_t index;   ///< Which Task of the orders; taking and leaving an object share it.
  double metres{0.0};  ///< To do it, leave what it takes, and go back. From schedule.
};

/// Why a plan cannot be done.
struct PlanError
{
  enum class Kind
  {
    Malformed,    ///< It does not match the catalog: Interpret made a mistake.
    Impossible,   ///< The Tasks are fine, but not in that order.
  };

  Kind kind;
  std::string reason;  // for Impossible, what she cannot do, for Say
};

/// The plan without the searches that the next Task repeats. The model sometimes writes
/// "find Alex in the hallway and guide them to the fridge" as FindPerson and GuidePerson,
/// but the Tasks for a person already look for that person. What only the search said,
/// who or where, goes to the next Task.
[[nodiscard]] Plan withoutRepeatedSearches(Plan plan, const TaskCatalog & catalog);

/// Adds to orders the Tasks of another one, with the next command_id. An order that starts
/// with somebody who is "here" means the instruction point, and she may be far by then.
void addOrder(Plan & orders, const Plan & order, const TaskCatalog & catalog);

/// The trees of a plan, in XML. checks asks the knowledge base, without moving,
/// whether the plan can be done, and says why not. plan does it.
struct CompiledPlan
{
  std::string checks;
  std::string plan;
};

/// Turns a plan into behavior trees. Its own is a Sequence with one SubTree per
/// Task, named as the Task and with its arguments as ports.
class PlanCompiler
{
public:
  /// tasksTree is the file that includes the tree of every Task. catalog must
  /// outlive the compiler.
  PlanCompiler(const TaskCatalog & catalog, std::filesystem::path tasksTree);

  /// Checks every Task and argument against the catalog, and that no object is
  /// left before it is taken.
  [[nodiscard]] std::variant<CompiledPlan, PlanError> compile(const Plan & plan) const;

  /// The same for what is left of an order: steps has the number of each Task of plan in
  /// the order, and orderSize how many it has, so that {@step} still counts the Tasks of
  /// the order.
  [[nodiscard]] std::variant<CompiledPlan, PlanError> compile(
    const Plan & plan, const std::vector<std::size_t> & steps, std::size_t orderSize) const;

  /// The plan for RunPlan of several orders joined with addOrder, which have to compile one
  /// by one. scheduled has their Tasks as she will do them, and orders as somebody said them,
  /// to tell which one failed: then she leaves only the rest of that order. The same if there
  /// is no time left for a Task until {@deadline}, driving at speed (m/s).
  ///
  /// It writes in {@step} the index of the Task that runs, in {@done} those that are over,
  /// "0;2;", and in {@lost} the command_id of the orders that she left.
  [[nodiscard]] std::string compileTogether(
    const Plan & orders, const std::vector<PendingTask> & scheduled, double speed) const;

  [[nodiscard]] const TaskCatalog & catalog() const noexcept {return m_catalog;}

private:
  const TaskCatalog & m_catalog;
  std::filesystem::path m_tasksTree;
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_COMPILER_HPP_
