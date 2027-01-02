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

#ifndef JUSTINA_EXECUTIVE__PLAN_SCHEDULER_HPP_
#define JUSTINA_EXECUTIVE__PLAN_SCHEDULER_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "justina_executive/plan_compiler.hpp"

namespace justina_executive
{

/// Metres of the map.
struct Point
{
  double x;
  double y;
};

/// A place of the knowledge base, and where she stands there.
struct Stop
{
  std::string place;
  std::optional<Point> position;  ///< Nothing if nobody knows.
};

/// Where a Task starts and ends: BringObject goes from the object to its destination.
struct Route
{
  Stop start;
  Stop end;
};

/// Where she is, and where she has to end.
struct Trip
{
  Point start;
  Point home;
};

/// What is left of several orders, in the order of the shortest way, in straight lines.
/// routes has one Route for each Task. first is the index of a Task that cannot wait, such as
/// when somebody already follows her.
///
/// BringObject may become a PickObject and a PlaceObject with something else in between. If
/// an interleaved way is as short as any other, give or take half a metre, she takes it.
///
/// The Tasks of an order never change their order, and neither do those of two orders that
/// depend on each other: to count the drinks of a table is not the same before and after
/// taking one. She never holds more than two objects, nor guides or follows somebody with
/// one in the hand. A PlaceObject without its PickObject is for what she already holds.
///
/// Without such a way, or with more than 12 Tasks (BringObject counts as two), they stay as
/// they were said.
[[nodiscard]] std::vector<PendingTask> schedule(
  const std::vector<PendingTask> & pending, const std::vector<Route> & routes, const Trip & trip,
  std::optional<std::size_t> first = std::nullopt);

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__PLAN_SCHEDULER_HPP_
