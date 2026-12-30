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

#ifndef JUSTINA_MANIPULATION__MANIPULATION_CONFIG_HPP_
#define JUSTINA_MANIPULATION__MANIPULATION_CONFIG_HPP_

#include <string>
#include <vector>

namespace justina_manipulation
{

/// How to take an object, in metres. config/manipulation.yaml explains each value.
struct GraspConfig
{
  double maxWidth{0.12};
  double fingerRoom{0.025};
  double tallHeight{0.08};
  double holdHeight{0.07};
};

/// What Pick, Place and Handover take from config/manipulation.yaml, which explains each value.
/// The defaults are those of the parameters.
struct ManipulationConfig
{
  std::vector<std::string> closeRoute{"carry", "over_edge"};
  std::vector<std::string> openRoute{"raised"};
  double carrySpeed{0.4};    // of the usual one
  double approach{0.07};     // m
  double lift{0.05};         // m
  double drop{0.005};        // m
  int graspTries{3};
  double closedAngle{0.05};  // rad
  double handoverTimeout{20.0};  // s
  double closeDelay{6.0};    // s
  GraspConfig grasp{};
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__MANIPULATION_CONFIG_HPP_
