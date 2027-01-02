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

#include "justina_executive/plan_amender.hpp"

#include <algorithm>
#include <charconv>
#include <map>
#include <sstream>
#include <stdexcept>

namespace justina_executive
{

namespace
{

using justina_interfaces::msg::ParamPatch;
using justina_interfaces::msg::PlannedTask;
using Arg = PlannedTask::_args_type::value_type;

[[nodiscard]] std::string valueOf(const PlannedTask & task, std::string_view name)
{
  const auto arg = std::ranges::find(task.args, name, &Arg::key);
  return arg == task.args.end() ? "" : arg->value;
}

/// Writes an argument, or removes it if value is empty.
void setArg(PlannedTask & task, const std::string & name, const std::string & value)
{
  std::erase_if(task.args, [&name](const Arg & arg) {return arg.key == name;});
  if (!value.empty()) {
    auto & arg = task.args.emplace_back();
    arg.key = name;
    arg.value = value;
  }
}

[[nodiscard]] std::string kindOf(
  const PlannedTask & task, std::string_view name, const TaskCatalog & catalog)
{
  const auto * spec = catalog.find(task.task);
  if (spec == nullptr) {
    return "";
  }
  const auto arg = std::ranges::find(spec->args, name, &ArgSpec::name);
  return arg == spec->args.end() ? "" : arg->kind;
}

/// Two Tasks may name the same thing with other arguments: the location of a GoTo is the
/// source of the BringObject that follows. So it goes by the value and what it is.
void replaceValue(Plan & plan, const ParamPatch & patch, const TaskCatalog & catalog)
{
  const auto patched = std::ranges::find_if(
    plan, [&patch](const PlannedTask & task) {
      return valueOf(task, patch.parameter) == patch.old_value;
    });
  if (patched == plan.end()) {
    return;
  }
  const auto kind = kindOf(*patched, patch.parameter, catalog);
  for (auto & task : plan) {
    for (auto & arg : task.args) {
      if (arg.value == patch.old_value && kindOf(task, arg.key, catalog) == kind) {
        arg.value = patch.new_value;
      }
    }
  }
}

/// Whether the change can be written in the Task: it has an argument that nobody said.
[[nodiscard]] bool canTake(
  const PlannedTask & task, const ParamPatch & patch, const TaskCatalog & catalog)
{
  return !kindOf(task, patch.parameter, catalog).empty() && valueOf(task, patch.parameter).empty();
}

/// What nobody said belongs to no other Task, so only one gets it: the one that is running
/// or, if it has no such argument, the next one that does.
void addValue(
  Plan & plan, const ParamPatch & patch, std::size_t step, const TaskCatalog & catalog)
{
  const auto isFree = [&patch, &catalog](const PlannedTask & task) {
      return canTake(task, patch, catalog);
    };
  const auto running = plan.begin() + static_cast<Plan::difference_type>(step);
  auto task = std::find_if(running, plan.end(), isFree);
  if (task == plan.end()) {
    task = std::find_if(plan.begin(), running, isFree);
  }
  if (task != plan.end()) {
    setArg(*task, patch.parameter, patch.new_value);
  }
}

[[nodiscard]] bool leavesObject(const PlannedTask & task)
{
  return task.task == "BringObject" || task.task == "PlaceObject";
}

/// Whether the object is still in the hand: no Task that is done has left it.
[[nodiscard]] bool isHeld(const TakenObject & object, const Plan & plan, std::size_t step)
{
  const auto name = valueOf(plan[object.step], "object");
  for (auto i = object.step; i < std::min(step, plan.size()); ++i) {
    if (leavesObject(plan[i]) && valueOf(plan[i], "object") == name) {
      return false;
    }
  }
  return true;
}

/// Whether what she took is what the order says now, and from there.
[[nodiscard]] bool isStillWanted(
  const TakenObject & object, const PlannedTask & before, const PlannedTask & now)
{
  const auto wanted = valueOf(now, "object");
  const auto source = valueOf(now, "source");
  return (wanted == valueOf(before, "object") || wanted == object.id) &&
         (source == valueOf(before, "source") || source == object.from);
}

/// One of several orders, as amendPlan wants it.
struct Order
{
  Plan plan;
  std::vector<std::size_t> indexes;  // of its Tasks, in all the orders
  Progress progress;
};

[[nodiscard]] std::map<std::uint32_t, Order> separate(
  const Plan & orders, const OrdersProgress & progress)
{
  std::map<std::uint32_t, Order> separated;
  for (std::size_t i = 0; i < orders.size(); ++i) {
    const auto id = orders[i].command_id;
    if (progress.lost.contains(id)) {
      continue;
    }
    auto & order = separated[id];
    for (const auto & object : progress.taken) {
      if (object.step == i) {
        order.progress.taken.push_back({order.plan.size(), object.id, object.from});
      }
    }
    // She does the Tasks of an order one after the other.
    order.progress.step += progress.done.contains(i) ? 1 : 0;
    order.plan.push_back(orders[i]);
    order.indexes.push_back(i);
  }
  return separated;
}

/// The command_id of the orders that the change may be for.
[[nodiscard]] std::vector<std::uint32_t> ordersOf(
  const ParamPatch & patch, const std::map<std::uint32_t, Order> & orders,
  const TaskCatalog & catalog)
{
  const auto hasValue = [&](const PlannedTask & task) {
      return patch.old_value.empty() ? canTake(task, patch, catalog) :
             valueOf(task, patch.parameter) == patch.old_value;
    };
  std::vector<std::uint32_t> unfinished;
  std::vector<std::uint32_t> finished;
  for (const auto & [id, order] : orders) {
    if (std::ranges::any_of(order.plan, hasValue) &&
      (patch.command_id == 0 || patch.command_id == id))
    {
      (order.progress.step < order.plan.size() ? unfinished : finished).push_back(id);
    }
  }
  return unfinished.empty() ? finished : unfinished;
}

/// What is left of a Task if she holds its object: nothing of a PickObject.
[[nodiscard]] std::optional<PlannedTask> withObjectInHand(PlannedTask task)
{
  if (task.task == "PickObject") {
    return std::nullopt;
  }
  task.task = "PlaceObject";
  setArg(task, "source", "");
  return task;
}

}  // namespace

std::vector<TakenObject> parseTaken(std::string_view text)
{
  std::vector<TakenObject> taken;
  std::istringstream entries{std::string{text}};
  for (std::string entry; std::getline(entries, entry, ';'); ) {
    std::istringstream fields{entry};
    std::string step;
    TakenObject object{};
    std::getline(fields, step, ',');
    std::getline(fields, object.id, ',');
    std::getline(fields, object.from);
    const auto * end = step.data() + step.size();
    const auto [last, error] = std::from_chars(step.data(), end, object.step);
    if (error != std::errc{} || last != end || object.id.empty() || object.from.empty()) {
      throw std::invalid_argument{"not a taken object: '" + entry + "'"};
    }
    taken.push_back(std::move(object));
  }
  return taken;
}

Amendment amendPlan(
  const Plan & plan, const Progress & progress, const std::optional<ParamPatch> & patch,
  const TaskCatalog & catalog)
{
  const auto step = std::min(progress.step, plan.size());
  Amendment amendment;
  amendment.order = plan;
  if (patch && patch->old_value.empty()) {
    addValue(amendment.order, *patch, step, catalog);
  } else if (patch) {
    replaceValue(amendment.order, *patch, catalog);
  }

  // The same order, with what she knows by now of the objects that she took.
  Plan known = amendment.order;
  for (const auto & object : progress.taken) {
    if (object.step >= plan.size()) {
      throw std::invalid_argument{"no Task took '" + object.id + "'"};
    }
    const auto & now = amendment.order[object.step];
    const auto wanted = valueOf(now, "object");
    const bool isInHand = isHeld(object, plan, step);
    if (!isStillWanted(object, plan[object.step], now)) {
      if (isInHand) {
        amendment.leftover = object;
      }
      continue;
    }
    for (auto i = object.step; i < known.size(); ++i) {
      if (valueOf(known[i], "object") != wanted) {
        continue;
      }
      setArg(known[i], "object", object.id);
      if (i == object.step && !kindOf(known[i], "source", catalog).empty()) {
        // If she left it somewhere, the knowledge base knows where.
        setArg(known[i], "source", isInHand ? object.from : "");
      }
      if (leavesObject(known[i])) {
        break;  // a Task after this one is for another object
      }
    }
  }

  bool isAfterChange = false;
  for (std::size_t i = 0; i < known.size(); ++i) {
    const bool isChanged = amendment.order[i] != plan[i];
    const bool isDone = i < step && !isChanged;
    isAfterChange = isAfterChange || isChanged;
    if (isDone && leavesObject(known[i])) {
      continue;
    }
    if (isDone && known[i].task == "PickObject") {
      // Doing it again costs nothing while she holds it.
      const bool isInHand = std::ranges::any_of(
        progress.taken, [&](const TakenObject & object) {
          return object.step == i && isHeld(object, plan, step);
        });
      if (!isInHand) {
        continue;
      }
    } else if (isDone && !isAfterChange) {
      continue;
    }
    amendment.rest.push_back(known[i]);
    amendment.steps.push_back(i);
    if (i < step && known[i].task == "PlaceObject") {
      amendment.rest.back().task = "BringObject";  // she does not hold it any more
    }
  }
  return amendment;
}

OrdersAmendment amendOrders(
  const Plan & orders, const OrdersProgress & progress, const std::optional<ParamPatch> & patch,
  const TaskCatalog & catalog)
{
  const auto separated = separate(orders, progress);
  const auto candidates =
    patch ? ordersOf(*patch, separated, catalog) : std::vector<std::uint32_t>{};
  const auto changed = candidates.size() == 1 ? std::optional{candidates.front()} : std::nullopt;
  OrdersAmendment amendment;
  amendment.isAmbiguous = candidates.size() > 1;
  amendment.orders = orders;
  for (const auto & [id, order] : separated) {
    auto amended = amendPlan(
      order.plan, order.progress, id == changed ? patch : std::nullopt, catalog);
    for (std::size_t i = 0; i < amended.order.size(); ++i) {
      amendment.orders[order.indexes[i]] = amended.order[i];
    }
    for (std::size_t i = 0; i < amended.rest.size(); ++i) {
      const auto & task = amended.rest[i];
      const bool isInHand = std::ranges::any_of(
        order.progress.taken, [&](const TakenObject & object) {
          return object.step == amended.steps[i] && object.id == valueOf(task, "object") &&
                 isHeld(object, order.plan, order.progress.step);
        });
      if (const auto left = isInHand ? withObjectInHand(task) : std::optional{task}) {
        amendment.pending.push_back({*left, order.indexes[amended.steps[i]]});
      }
    }
    if (id == changed) {
      amendment.changed = std::move(amended);
    }
  }
  if (const auto & leftover = amendment.changed.leftover) {
    PlannedTask putBack;
    putBack.task = "PlaceObject";
    putBack.command_id = orders.back().command_id + 1;
    setArg(putBack, "object", leftover->id);
    setArg(putBack, "destination", leftover->from);
    // The first one: she may need that hand.
    amendment.pending.insert(amendment.pending.begin(), {putBack, orders.size()});
    amendment.orders.push_back(std::move(putBack));
  }
  return amendment;
}

}  // namespace justina_executive
