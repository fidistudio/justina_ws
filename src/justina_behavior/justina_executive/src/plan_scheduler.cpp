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

#include "justina_executive/plan_scheduler.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace justina_executive
{

namespace
{

using justina_interfaces::msg::PlannedTask;

constexpr std::size_t kMaxSteps{12};  // three orders of four: some 35000 ways
constexpr std::size_t kHands{2};
// m: less than what she moves in front of a table to reach an object.
constexpr double kTie{0.5};

using Steps = std::bitset<kMaxSteps>;

/// A Task, or half of a BringObject.
struct Step
{
  PlannedTask task;
  std::size_t index;
  Route route;
  Steps before;  // the steps that have to be done first
};

[[nodiscard]] std::string valueOf(const PlannedTask & task, std::string_view name)
{
  const auto arg = std::ranges::find(task.args, name, &PlannedTask::_args_type::value_type::key);
  return arg == task.args.end() ? "" : arg->value;
}

[[nodiscard]] bool isOneOf(const PlannedTask & task, std::initializer_list<std::string_view> names)
{
  return std::ranges::find(names, task.task) != names.end();
}

/// Whether what two Tasks of different orders do depends on which one goes first.
[[nodiscard]] bool dependOnEachOther(const Step & a, const Step & b)
{
  const auto shares = [&a, &b](std::string_view name) {
      const auto value = valueOf(a.task, name);
      return !value.empty() && value == valueOf(b.task, name);
    };
  if (shares("object") || shares("person")) {
    return true;
  }
  const auto isIn = [](const std::string & place, const Route & route) {
      return !place.empty() && (place == route.start.place || place == route.end.place);
    };
  if (!isIn(a.route.start.place, b.route) && !isIn(a.route.end.place, b.route)) {
    return false;
  }
  const auto movesSomething = [](const Step & step) {
      return isOneOf(step.task, {"PickObject", "PlaceObject", "GuidePerson", "FollowPerson"});
    };
  const bool areBothLeft = a.task.task == "PlaceObject" && b.task.task == "PlaceObject";
  return (movesSomething(a) || movesSomething(b)) && !areBothLeft;
}

/// BringObject as a PickObject and a PlaceObject; the others, as they are.
[[nodiscard]] std::vector<Step> split(const PendingTask & pending, const Route & route)
{
  const auto & [task, index, metres] = pending;
  if (task.task != "BringObject") {
    return {{task, index, route, {}}};
  }
  PlannedTask pick = task;
  pick.task = "PickObject";
  std::erase_if(pick.args, [](const auto & arg) {return arg.key == "destination";});
  PlannedTask place = task;
  place.task = "PlaceObject";
  std::erase_if(place.args, [](const auto & arg) {return arg.key == "source";});
  return {
    {pick, index, {route.start, route.start}, {}}, {place, index, {route.end, route.end}, {}}};
}

void findWhatGoesBefore(std::vector<Step> & steps, std::optional<std::size_t> first)
{
  for (std::size_t i = 0; i < steps.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      steps[i].before[j] = steps[i].task.command_id == steps[j].task.command_id ||
        dependOnEachOther(steps[i], steps[j]);
    }
  }
  const auto urgent = std::ranges::find(steps, first, &Step::index);
  if (urgent != steps.end()) {
    urgent->before.reset();
    for (auto & step : steps) {
      step.before[urgent - steps.begin()] = &step != &*urgent;
    }
  }
}

[[nodiscard]] double distance(Point a, Point b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

/// Where a step ends if it starts from here, and the metres to get there. A place that nobody
/// knows is wherever she is.
[[nodiscard]] std::pair<Point, double> walk(Point here, const Route & route)
{
  const auto start = route.start.position.value_or(here);
  const auto end = route.end.position.value_or(start);
  return {end, distance(here, start) + distance(start, end)};
}

/// Tries every way, in the order that she heard the Tasks, and leaves the ones that are
/// already longer than the best.
class Search
{
public:
  Search(const std::vector<Step> & steps, const Trip & trip)
  : m_steps{steps},
    m_home{trip.home}
  {
    for (std::size_t i = 0; i < steps.size(); ++i) {
      const auto & task = steps[i].task;
      const auto isItsPick = [&task](const Step & other) {
          return other.task.task == "PickObject" && other.task.command_id == task.command_id &&
                 valueOf(other.task, "object") == valueOf(task, "object");
        };
      const auto end = steps.begin() + static_cast<std::ptrdiff_t>(i);
      if (task.task == "PlaceObject" && std::none_of(steps.begin(), end, isItsPick)) {
        m_held.emplace(task.command_id, valueOf(task, "object"));
      }
    }
    visit(trip.start, 0.0);
  }

  /// Empty if there is none.
  [[nodiscard]] const std::vector<std::size_t> & best() const
  {
    return m_interleaved.metres <= m_shortest.metres + kTie ? m_interleaved.way : m_shortest.way;
  }

private:
  struct Found
  {
    std::vector<std::size_t> way;
    double metres{std::numeric_limits<double>::infinity()};
  };

  void visit(Point here, double metres)
  {
    if (metres > m_shortest.metres + kTie) {
      return;
    }
    if (m_way.size() == m_steps.size()) {
      const auto total = metres + distance(here, m_home);
      auto & found = isInterleaved() ? m_interleaved : m_shortest;
      // So that rounding does not choose between two ways as long as each other.
      if (total < found.metres - 1e-6) {
        found = {m_way, total};
      }
      return;
    }
    for (std::size_t i = 0; i < m_steps.size(); ++i) {
      const auto & step = m_steps[i];
      if (m_done[i] || (step.before & ~m_done).any() || !hasHandsFor(step.task)) {
        continue;
      }
      const auto [end, length] = walk(here, step.route);
      const auto held = m_held;
      hold(step.task);
      m_done.set(i);
      m_way.push_back(i);
      visit(end, metres + length);
      m_way.pop_back();
      m_done.reset(i);
      m_held = held;
    }
  }

  [[nodiscard]] bool hasHandsFor(const PlannedTask & task) const
  {
    return task.task == "PickObject" ? m_held.size() < kHands :
           !isOneOf(task, {"GuidePerson", "FollowPerson"}) || m_held.empty();
  }

  void hold(const PlannedTask & task)
  {
    const std::pair object{task.command_id, valueOf(task, "object")};
    if (task.task == "PickObject") {
      m_held.insert(object);
    } else if (task.task == "PlaceObject") {
      m_held.erase(object);
    }
  }

  /// Whether she leaves an order, goes somewhere for another one, and comes back to it.
  [[nodiscard]] bool isInterleaved() const
  {
    std::set<std::uint32_t> left;
    std::uint32_t current{0};
    for (const auto i : m_way) {
      const auto & step = m_steps[i];
      if (!step.route.start.position || step.task.command_id == current) {
        continue;
      }
      if (left.contains(step.task.command_id)) {
        return true;
      }
      left.insert(current);
      current = step.task.command_id;
    }
    return false;
  }

  const std::vector<Step> & m_steps;
  Point m_home;
  std::vector<std::size_t> m_way;
  Steps m_done;
  std::set<std::pair<std::uint32_t, std::string>> m_held;
  Found m_shortest;
  Found m_interleaved;
};

}  // namespace

std::vector<PendingTask> schedule(
  const std::vector<PendingTask> & pending, const std::vector<Route> & routes, const Trip & trip,
  std::optional<std::size_t> first)
{
  if (routes.size() != pending.size()) {
    throw std::invalid_argument{"schedule: a route for each Task"};
  }
  std::vector<Step> steps;
  for (std::size_t i = 0; i < pending.size(); ++i) {
    std::ranges::move(split(pending[i], routes[i]), std::back_inserter(steps));
  }
  std::vector<std::size_t> way;
  if (steps.size() <= kMaxSteps) {
    findWhatGoesBefore(steps, first);
    way = Search{steps, trip}.best();
  }
  if (way.empty()) {  // as they were said
    way.resize(steps.size());
    std::iota(way.begin(), way.end(), std::size_t{0});
  }

  std::vector<PendingTask> plan;
  Point here = trip.start;
  for (const auto i : way) {
    const auto & step = steps[i];
    const auto [end, metres] = walk(here, step.route);
    here = end;
    if (!plan.empty() && plan.back().index == step.index) {
      // With nothing in between, it is a BringObject again. Its metres are already there.
      plan.back().task.task = "BringObject";
      std::ranges::copy_if(
        step.task.args, std::back_inserter(plan.back().task.args),
        [](const auto & arg) {return arg.key == "destination";});
      continue;
    }
    const auto other = std::find_if(
      steps.begin() + static_cast<std::ptrdiff_t>(i) + 1, steps.end(),
      [&step](const Step & half) {return half.index == step.index;});
    const Route rest = other == steps.end() ? Route{} : other->route;
    const auto [last, more] = walk(end, rest);
    plan.push_back({step.task, step.index, metres + more + distance(last, trip.home)});
  }
  return plan;
}

}  // namespace justina_executive
