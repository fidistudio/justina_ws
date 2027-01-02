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

#include "justina_executive/plan_compiler.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "justina_executive/plan_narrator.hpp"

namespace justina_executive
{

namespace
{

using justina_interfaces::msg::PlannedTask;

[[nodiscard]] const std::string * findArg(const PlannedTask & step, std::string_view name)
{
  const auto arg = std::ranges::find(step.args, name, &PlannedTask::_args_type::value_type::key);
  return arg == step.args.end() ? nullptr : &arg->value;
}

/// Ids and the words of a text are plain, so nothing else gets into the XML.
[[nodiscard]] bool isPlain(std::string_view value, std::string_view kind)
{
  const std::string_view others = kind == "text" ? " '" : "_-";
  return !value.empty() && std::ranges::all_of(
    value, [others](char c) {
      return std::isalnum(static_cast<unsigned char>(c)) != 0 ||
             others.find(c) != std::string_view::npos;
    });
}

[[nodiscard]] std::optional<PlanError> checkArgs(const PlannedTask & step, const TaskSpec & task)
{
  const auto malformed = [&step](const std::string & reason) {
      return PlanError{PlanError::Kind::Malformed, step.task + ": " + reason};
    };
  for (const auto & arg : step.args) {
    const auto spec = std::ranges::find(task.args, arg.key, &ArgSpec::name);
    if (spec == task.args.end()) {
      return malformed("unknown argument " + arg.key);
    }
    if (!isPlain(arg.value, spec->kind)) {
      return malformed("'" + arg.value + "' is not a " + spec->kind);
    }
  }
  for (const auto & arg : task.args) {
    if (!arg.isOptional && findArg(step, arg.name) == nullptr) {
      return malformed("no " + arg.name);
    }
  }
  return std::nullopt;
}

[[nodiscard]] bool isOptionalPlace(const ArgSpec & arg)
{
  return arg.kind == "location" && arg.isOptional;
}

/// Takes the arguments of a FindPerson into the Task that follows, if it is for the same
/// person at the same place. False, and no changes, if it is not.
[[nodiscard]] bool takeSearch(
  const PlannedTask & search, PlannedTask & next, const TaskCatalog & catalog)
{
  const auto * task = catalog.find(next.task);
  if (search.task != "FindPerson" || task == nullptr) {
    return false;
  }
  const auto person = std::ranges::find(task->args, "person", &ArgSpec::kind);
  const auto place = std::ranges::find_if(task->args, isOptionalPlace);
  if (person == task->args.end() || place == task->args.end()) {
    return false;
  }
  PlannedTask merged = next;
  for (const auto & [from, to] :
    {std::pair{"person", person->name}, std::pair{"location", place->name}})
  {
    const auto * wanted = findArg(search, from);
    const auto * given = findArg(next, to);
    if (wanted == nullptr) {
      continue;
    }
    if (given != nullptr && *given != *wanted) {
      return false;
    }
    if (given == nullptr) {
      auto & arg = merged.args.emplace_back();
      arg.key = to;
      arg.value = *wanted;
    }
  }
  next = std::move(merged);
  return true;
}

/// She may hold an object since before the plan, and then PlaceObject comes
/// first. After taking anything, an object nobody took is a step that is missing.
[[nodiscard]] std::optional<PlanError> checkOrder(const Plan & plan)
{
  std::set<std::string> held;
  bool hasTaken = false;
  for (const auto & step : plan) {
    const auto * object = findArg(step, "object");
    if (step.task == "PickObject") {
      held.insert(*object);
      hasTaken = true;
    } else if (step.task == "BringObject") {
      held.erase(*object);
      hasTaken = true;
    } else if (step.task == "PlaceObject" && held.erase(*object) == 0 && hasTaken) {
      return PlanError{
        PlanError::Kind::Impossible, "leave the " + *object + " without taking it first"};
    }
  }
  return std::nullopt;
}

/// The arguments that the person did not say are empty ports.
[[nodiscard]] std::string toXml(const PlannedTask & step, const TaskSpec & task)
{
  std::string xml = "      <SubTree ID=\"" + task.name + '"';
  for (const auto & arg : task.args) {
    const auto * value = findArg(step, arg.name);
    xml += ' ' + arg.name + "=\"" + (value == nullptr ? "" : *value) + '"';
  }
  if (const auto * taken = findArg(step, "object_id")) {
    xml += " object_id=\"" + *taken + '"';  // an output: see withTakenObject
  }
  return xml + "/>\n";
}

/// The Task i, but a PlaceObject leaves what the PickObject of its order took: the coke, if
/// somebody said the drinks. PickObject writes it in {taken_<order>_<object>}.
[[nodiscard]] PlannedTask withTakenObject(const std::vector<PendingTask> & plan, std::size_t i)
{
  PlannedTask step = plan[i].task;
  const bool isTaken = step.task == "PlaceObject" && std::any_of(
    plan.begin(), plan.begin() + static_cast<std::ptrdiff_t>(i),
    [&step](const PendingTask & other) {
      return other.task.task == "PickObject" && other.task.command_id == step.command_id &&
             *findArg(other.task, "object") == *findArg(step, "object");
    });
  if (step.task == "PickObject" || isTaken) {
    const auto entry =
      "{taken_" + std::to_string(step.command_id) + '_' + *findArg(step, "object") + '}';
    if (isTaken) {
      std::ranges::find(step.args, "object", &PlannedTask::_args_type::value_type::key)->value =
        entry;
    } else {
      auto & arg = step.args.emplace_back();
      arg.key = "object_id";
      arg.value = entry;
    }
  }
  return step;
}

/// One check per place where the Task takes or leaves its object. She takes it from an
/// optional place, because without it she looks for the object, and leaves it on the others.
[[nodiscard]] std::string checksOf(const PlannedTask & step, const TaskSpec & task)
{
  std::string xml;
  for (const auto & arg : task.args) {
    if (arg.needsSurface) {
      const auto * place = findArg(step, arg.name);
      xml += "      <SubTree ID=\"";
      xml += arg.isOptional ? "CheckSource\" object=\"" + *findArg(step, "object") : "CheckTable";
      xml += "\" place=\"" + (place == nullptr ? "" : *place) + "\"/>\n";
    }
  }
  return xml;
}

/// Tells the mission which Task runs, from 0, in case somebody interrupts it.
[[nodiscard]] std::string stepMark(std::size_t step)
{
  return "      <Script code=\"@step := " + std::to_string(step) + "\"/>\n";
}

/// The variable of the plan that is true once a Task of the order has failed.
[[nodiscard]] std::string lostFlag(std::uint32_t order)
{
  return "is_lost_" + std::to_string(order);
}

[[nodiscard]] std::string treeOf(
  const std::filesystem::path & tasksTree, const std::string & steps)
{
  return "<root BTCPP_format=\"4\" main_tree_to_execute=\"Plan\">\n"
         "  <include path=\"" + tasksTree.string() + "\"/>\n"
         "  <BehaviorTree ID=\"Plan\">\n    <Sequence>\n" + steps +
         "    </Sequence>\n  </BehaviorTree>\n</root>\n";
}

}  // namespace

Plan withoutRepeatedSearches(Plan plan, const TaskCatalog & catalog)
{
  Plan shorter;
  for (std::size_t i = 0; i < plan.size(); ++i) {
    if (i + 1 == plan.size() || !takeSearch(plan[i], plan[i + 1], catalog)) {
      shorter.push_back(plan[i]);
    }
  }
  return shorter;
}

void addOrder(Plan & orders, const Plan & order, const TaskCatalog & catalog)
{
  const auto id = orders.empty() ? 1U : orders.back().command_id + 1;
  for (std::size_t i = 0; i < order.size(); ++i) {
    auto & step = orders.emplace_back(order[i]);
    step.command_id = id;
    const auto * task = catalog.find(step.task);
    if (i > 0 || id == 1 || task == nullptr) {
      continue;
    }
    const auto person = std::ranges::find(task->args, "person", &ArgSpec::kind);
    const auto place = std::ranges::find_if(task->args, isOptionalPlace);
    const bool isForOperator =  // she tells it at the end
      step.task == "GiveInformation" && findArg(step, "person") == nullptr;
    if (person != task->args.end() && place != task->args.end() && !isForOperator &&
      findArg(step, place->name) == nullptr)
    {
      auto & arg = step.args.emplace_back();
      arg.key = place->name;
      arg.value = "instruction_point";
    }
  }
}

PlanCompiler::PlanCompiler(const TaskCatalog & catalog, std::filesystem::path tasksTree)
: m_catalog{catalog},
  m_tasksTree{std::move(tasksTree)}
{
}

std::variant<CompiledPlan, PlanError> PlanCompiler::compile(const Plan & plan) const
{
  std::vector<std::size_t> steps(plan.size());
  std::iota(steps.begin(), steps.end(), std::size_t{0});
  return compile(plan, steps, plan.size());
}

std::variant<CompiledPlan, PlanError> PlanCompiler::compile(
  const Plan & plan, const std::vector<std::size_t> & steps, std::size_t orderSize) const
{
  if (steps.size() != plan.size()) {
    throw std::invalid_argument{"compile: a number for each Task"};
  }
  if (plan.empty()) {
    return PlanError{PlanError::Kind::Malformed, "no Tasks"};
  }
  std::string checks{"      <AlwaysSuccess/>\n"};  // a Sequence cannot be empty
  std::string xml;
  for (std::size_t i = 0; i < plan.size(); ++i) {
    const auto & step = plan[i];
    const auto * task = m_catalog.find(step.task);
    if (task == nullptr) {
      return PlanError{PlanError::Kind::Malformed, "unknown Task " + step.task};
    }
    if (auto error = checkArgs(step, *task)) {
      return *std::move(error);
    }
    checks += checksOf(step, *task);
    xml += stepMark(steps[i]) + toXml(step, *task);
  }
  xml += stepMark(orderSize);
  if (auto error = checkOrder(plan)) {
    return *std::move(error);
  }
  return CompiledPlan{treeOf(m_tasksTree, checks), treeOf(m_tasksTree, xml)};
}

std::string PlanCompiler::compileTogether(
  const Plan & orders, const std::vector<PendingTask> & scheduled, double speed) const
{
  std::map<std::uint32_t, Plan> byOrder;
  for (const auto & step : orders) {
    byOrder[step.command_id].push_back(step);
  }
  std::string xml{"      <AlwaysSuccess/>\n"};  // a Sequence cannot be empty
  for (const auto & [id, order] : byOrder) {
    xml += "      <Script code=\"" + lostFlag(id) + " := false\"/>\n";
  }
  for (std::size_t i = 0; i < scheduled.size(); ++i) {
    const auto & [step, index, metres] = scheduled[i];
    const auto id = step.command_id;
    const auto & task = *m_catalog.find(step.task);
    if (i > 0 && id != scheduled[i - 1].task.command_id) {
      xml += "      <Script code=\"@guided := ''\"/>\n";  // somebody of another order
    }
    const auto orLose = [&, id = id](const std::string & node, const std::string & reason) {
        return "      <Fallback _skipIf=\"" + lostFlag(id) + "\">\n" + node +
               "      <SubTree ID=\"LoseOrder\" reason=\"" + reason + "\" summary=\"" +
               narratePlan(byOrder.at(id), m_catalog) + "\" _onSuccess=\"" + lostFlag(id) +
               " := true; @lost := @lost .. '" + std::to_string(id) + ";'\"/>\n"
               "      </Fallback>\n";
      };
    const bool isHalf = std::any_of(
      scheduled.begin() + static_cast<std::ptrdiff_t>(i) + 1, scheduled.end(),
      [index = index](const PendingTask & other) {return other.index == index;});
    if (step.task != "PlaceObject") {  // what she already holds, she leaves
      const auto seconds = metres / speed + task.seconds +
        (isHalf ? m_catalog.find("PlaceObject")->seconds : 0.0);
      xml += orLose(
        "      <HasTime deadline=\"{@deadline}\" seconds=\"" +
        std::to_string(std::lround(seconds)) + "\"/>\n", "order.no_time");
    }
    xml += stepMark(index) + orLose(toXml(withTakenObject(scheduled, i), task), "order.failed");
    if (!isHalf) {
      xml += "      <Script _skipIf=\"" + lostFlag(id) + "\" code=\"@done := @done .. '" +
        std::to_string(index) + ";'\"/>\n";
    }
  }
  return treeOf(m_tasksTree, xml);
}

}  // namespace justina_executive
