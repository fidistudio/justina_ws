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

#ifndef JUSTINA_EXECUTIVE__PLAN_AMENDER_HPP_
#define JUSTINA_EXECUTIVE__PLAN_AMENDER_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/task_catalog.hpp"
#include "justina_interfaces/msg/param_patch.hpp"

namespace justina_executive
{

/// An object that she took while doing a plan.
struct TakenObject
{
  std::size_t step;  ///< The Task that took it, from 0.
  std::string id;    ///< The coke, if the Task said drinks.
  std::string from;  ///< The place where it was.
};

/// Reads what TakeObject writes: "0,coke,white_table;2,water,fridge;".
/// Throws std::invalid_argument if it is something else.
[[nodiscard]] std::vector<TakenObject> parseTaken(std::string_view text);

/// How far a plan got when somebody interrupted it.
struct Progress
{
  std::size_t step{0};  ///< The Task that was running; the size of the plan if it was over.
  std::vector<TakenObject> taken;
};

/// What to do after an interruption.
struct Amendment
{
  Plan order;  ///< The whole order with its change, to say it.
  Plan rest;   ///< What is left of it; it may be empty.
  std::vector<std::size_t> steps;  ///< Which Task of the order is each one of rest, from 0.
  std::optional<TakenObject> leftover;  ///< In the hand, but not in the order any more.
};

/// Puts the change in the plan, everywhere it has the old value, and goes on from where
/// she was. Without a patch the order is the same. A Task that was done is done again
/// only if it changed, or if it comes after one that did; what she already took or left
/// stays taken or left.
[[nodiscard]] Amendment amendPlan(
  const Plan & plan, const Progress & progress,
  const std::optional<justina_interfaces::msg::ParamPatch> & patch, const TaskCatalog & catalog);

/// How far she got with several orders (addOrder). The Tasks go by their index in all the
/// orders.
struct OrdersProgress
{
  std::set<std::size_t> done;
  std::set<std::uint32_t> lost;  ///< The command_id of the orders that she left.
  std::vector<TakenObject> taken;
};

struct OrdersAmendment
{
  Plan orders;  ///< With the change, and one more order to put back what she does not need.
  std::vector<PendingTask> pending;  ///< What is left of them; what she holds is only left.
  Amendment changed;  ///< The order that changed; empty if none did.
  bool isAmbiguous{false};  ///< Several orders have the old value, and the patch says none.
};

/// amendPlan for several orders. The change is only for one: the one that the patch says, or
/// the only one that has the old value. Those that are over count only if no other has it.
[[nodiscard]] OrdersAmendment amendOrders(
  const Plan & orders, const OrdersProgress & progress,
  const std::optional<justina_interfaces::msg::ParamPatch> & patch, const TaskCatalog & catalog);

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_AMENDER_HPP_
