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

#ifndef JUSTINA_EXECUTIVE__TASK_CATALOG_HPP_
#define JUSTINA_EXECUTIVE__TASK_CATALOG_HPP_

#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace justina_executive
{

/// One argument of a Task. kind says what it names: see config/tasks.yaml.
struct ArgSpec
{
  std::string name;
  std::string kind;
  bool isOptional{false};
  bool needsSurface{false};  // a place where the Task takes or leaves the object
};

/// What a person says and the arguments that Interpret should answer.
struct TaskExample
{
  std::string say;
  std::map<std::string, std::string> args;
};

/// One Task that Justina can be asked to do.
struct TaskSpec
{
  std::string name;
  std::string description;
  std::string narration;  // how she says it, see config/tasks.yaml
  bool isEnabled{true};
  double seconds{30.0};  // what it takes, without driving to its places
  std::vector<ArgSpec> args;  // in the order of the file
  std::vector<TaskExample> examples;
};

/// The Tasks of config/tasks.yaml: the only ones a plan may use.
class TaskCatalog
{
public:
  /// Throws std::invalid_argument, naming the Task, if the file has a mistake:
  /// an unknown kind, an example with an argument missing or left over, or a
  /// narration with an unknown argument.
  [[nodiscard]] static TaskCatalog fromYaml(const std::filesystem::path & file);

  explicit TaskCatalog(std::vector<TaskSpec> tasks);

  /// nullptr if there is no Task with that name or it is disabled.
  [[nodiscard]] const TaskSpec * find(std::string_view name) const noexcept;

  /// The enabled Tasks as Interpret wants them: a JSON array with the name,
  /// description, parameters (a JSON Schema) and examples of each one.
  [[nodiscard]] std::string toJsonSchema() const;

private:
  std::vector<TaskSpec> m_tasks;
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__TASK_CATALOG_HPP_
