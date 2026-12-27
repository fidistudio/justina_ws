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

#ifndef JUSTINA_EXECUTIVE__PLAN_NARRATOR_HPP_
#define JUSTINA_EXECUTIVE__PLAN_NARRATOR_HPP_

#include <string>

#include "justina_executive/plan_compiler.hpp"
#include "justina_executive/task_catalog.hpp"

namespace justina_executive
{

/// A plan in words, from the narration of each Task in the catalog: "take the
/// coke to the desk, and then go to the entrance". The plan must compile.
[[nodiscard]] std::string narratePlan(const Plan & plan, const TaskCatalog & catalog);

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_NARRATOR_HPP_
