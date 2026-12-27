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

#include "justina_executive/plan_narrator.hpp"

#include <algorithm>
#include <string>
#include <string_view>

namespace justina_executive
{

namespace
{

using justina_interfaces::msg::PlannedTask;

void replaceAll(std::string & text, std::string_view from, std::string_view to)
{
  for (auto at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) {
    text.replace(at, from.size(), to);
  }
}

/// Fills the {arguments} in. A part between brackets is said only if the plan
/// has its argument.
[[nodiscard]] std::string narrate(const PlannedTask & step, std::string text)
{
  for (const auto & arg : step.args) {
    std::string name = arg.value;
    std::ranges::replace(name, '_', ' ');
    replaceAll(text, "{" + arg.key + "}", name);
  }
  for (auto open = text.find('['); open != std::string::npos; open = text.find('[', open)) {
    const auto close = text.find(']', open);
    const bool isMissing = text.find('{', open) < close;
    if (isMissing) {
      text.erase(open, close - open + 1);
    } else {
      text.erase(close, 1);
      text.erase(open, 1);
    }
  }
  return text;
}

}  // namespace

std::string narratePlan(const Plan & plan, const TaskCatalog & catalog)
{
  std::string text;
  for (const auto & step : plan) {
    if (const auto * task = catalog.find(step.task)) {
      text += (text.empty() ? "" : ", and then ") + narrate(step, task->narration);
    }
  }
  return text;
}

}  // namespace justina_executive
