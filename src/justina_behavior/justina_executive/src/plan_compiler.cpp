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
#include <optional>
#include <set>
#include <string_view>
#include <utility>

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

/// The ids of the knowledge base are plain, so nothing else gets into the XML.
[[nodiscard]] bool isPlainId(std::string_view id)
{
  return !id.empty() && std::ranges::all_of(
    id, [](unsigned char c) {return std::isalnum(c) != 0 || c == '_' || c == '-';});
}

[[nodiscard]] std::optional<PlanError> checkArgs(const PlannedTask & step, const TaskSpec & task)
{
  const auto malformed = [&step](const std::string & reason) {
      return PlanError{PlanError::Kind::Malformed, step.task + ": " + reason};
    };
  for (const auto & arg : step.args) {
    if (std::ranges::find(task.args, arg.key, &ArgSpec::name) == task.args.end()) {
      return malformed("unknown argument " + arg.key);
    }
    if (!isPlainId(arg.value)) {
      return malformed("'" + arg.value + "' is not an id");
    }
  }
  for (const auto & arg : task.args) {
    if (!arg.isOptional && findArg(step, arg.name) == nullptr) {
      return malformed("no " + arg.name);
    }
  }
  return std::nullopt;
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
  return xml + "/>\n";
}

}  // namespace

PlanCompiler::PlanCompiler(const TaskCatalog & catalog, std::filesystem::path tasksTree)
: m_catalog{catalog},
  m_tasksTree{std::move(tasksTree)}
{
}

std::variant<std::string, PlanError> PlanCompiler::compile(const Plan & plan) const
{
  if (plan.empty()) {
    return PlanError{PlanError::Kind::Malformed, "no Tasks"};
  }
  std::string steps;
  for (const auto & step : plan) {
    const auto * task = m_catalog.find(step.task);
    if (task == nullptr) {
      return PlanError{PlanError::Kind::Malformed, "unknown Task " + step.task};
    }
    if (auto error = checkArgs(step, *task)) {
      return *std::move(error);
    }
    steps += toXml(step, *task);
  }
  if (auto error = checkOrder(plan)) {
    return *std::move(error);
  }
  return "<root BTCPP_format=\"4\" main_tree_to_execute=\"Plan\">\n"
         "  <include path=\"" + m_tasksTree.string() + "\"/>\n"
         "  <BehaviorTree ID=\"Plan\">\n    <Sequence>\n" + steps +
         "    </Sequence>\n  </BehaviorTree>\n</root>\n";
}

}  // namespace justina_executive
