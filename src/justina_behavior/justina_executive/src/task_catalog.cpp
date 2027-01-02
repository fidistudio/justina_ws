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

#include "justina_executive/task_catalog.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "nlohmann/json.hpp"
#include "yaml-cpp/yaml.h"

namespace justina_executive
{

namespace
{

constexpr std::array<std::string_view, 7> kArgKinds{
  "location", "object", "person", "description", "comparison", "trait", "text"};

[[nodiscard]] TaskSpec readTask(const std::string & name, const YAML::Node & node)
{
  TaskSpec task;
  task.name = name;
  task.description = node["description"].as<std::string>();
  task.narration = node["narration"].as<std::string>();
  task.isEnabled = node["enabled"].as<bool>(true);
  task.seconds = node["seconds"].as<double>(task.seconds);
  for (const auto & arg : node["args"]) {
    task.args.push_back({
          arg.first.as<std::string>(), arg.second["kind"].as<std::string>(),
          arg.second["optional"].as<bool>(false),
          arg.second["needs_surface"].as<bool>(false)});
  }
  for (const auto & example : node["examples"]) {
    task.examples.push_back({
          example["say"].as<std::string>(),
          example["args"].as<std::map<std::string, std::string>>()});
  }
  return task;
}

void check(const TaskSpec & task)
{
  if (!(task.seconds >= 0.0)) {
    throw std::invalid_argument{task.name + ": it cannot take less than no time"};
  }
  for (const auto & arg : task.args) {
    if (std::ranges::find(kArgKinds, arg.kind) == kArgKinds.end()) {
      throw std::invalid_argument{task.name + "." + arg.name + ": unknown kind " + arg.kind};
    }
    const auto object = std::ranges::find(task.args, "object", &ArgSpec::name);
    if (arg.needsSurface && (object == task.args.end() || object->isOptional)) {
      throw std::invalid_argument{task.name + "." + arg.name + ": a surface for what object?"};
    }
  }
  auto narration = task.narration;
  for (const auto & arg : task.args) {
    if (const auto at = narration.find("{" + arg.name + "}"); at != std::string::npos) {
      narration.erase(at, arg.name.size() + 2);
    }
  }
  if (narration.find_first_of("{}") != std::string::npos) {
    throw std::invalid_argument{task.name + ": unknown argument in the narration"};
  }
  for (const auto & example : task.examples) {
    const auto isKnown = [&task](const auto & given) {
        return std::ranges::find(task.args, given.first, &ArgSpec::name) != task.args.end();
      };
    const auto isThere = [&example](const ArgSpec & arg) {
        return arg.isOptional || example.args.contains(arg.name);
      };
    if (!std::ranges::all_of(example.args, isKnown) || !std::ranges::all_of(task.args, isThere)) {
      throw std::invalid_argument{
              task.name + ": the arguments of the example '" + example.say + "' do not match"};
    }
  }
}

// ordered_json keeps the arguments in the order of the file, which is the
// order in which the model will write them.
[[nodiscard]] nlohmann::ordered_json toJson(const TaskSpec & task)
{
  auto properties = nlohmann::ordered_json::object();
  auto required = nlohmann::ordered_json::array();
  for (const auto & arg : task.args) {
    properties[arg.name] = {{"type", "string"}, {"kind", arg.kind}};
    if (!arg.isOptional) {
      required.push_back(arg.name);
    }
  }
  auto examples = nlohmann::ordered_json::array();
  for (const auto & example : task.examples) {
    examples.push_back({{"say", example.say}, {"args", example.args}});
  }
  return {
    {"name", task.name},
    {"description", task.description},
    {"parameters", {
        {"type", "object"}, {"properties", std::move(properties)},
        {"required", std::move(required)}}},
    {"examples", std::move(examples)},
  };
}

}  // namespace

TaskCatalog TaskCatalog::fromYaml(const std::filesystem::path & file)
{
  std::vector<TaskSpec> tasks;
  try {
    for (const auto & entry : YAML::LoadFile(file.string())) {
      tasks.push_back(readTask(entry.first.as<std::string>(), entry.second));
    }
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument{file.string() + ": " + error.what()};
  }
  return TaskCatalog{std::move(tasks)};
}

TaskCatalog::TaskCatalog(std::vector<TaskSpec> tasks)
: m_tasks{std::move(tasks)}
{
  std::ranges::for_each(m_tasks, check);
}

const TaskSpec * TaskCatalog::find(std::string_view name) const noexcept
{
  const auto task = std::ranges::find(m_tasks, name, &TaskSpec::name);
  return task == m_tasks.end() || !task->isEnabled ? nullptr : &*task;
}

std::string TaskCatalog::toJsonSchema() const
{
  auto schema = nlohmann::ordered_json::array();
  for (const auto & task : m_tasks) {
    if (task.isEnabled) {
      schema.push_back(toJson(task));
    }
  }
  return schema.dump();
}

}  // namespace justina_executive
