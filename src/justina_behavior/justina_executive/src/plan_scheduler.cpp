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
[[nodiscard]] std::vector<Step> split(const PlannedTask & task, const Route & route)
{
  if (task.task != "BringObject") {
    return {{task, route, {}}};
  }
  PlannedTask pick = task;
  pick.task = "PickObject";
  std::erase_if(pick.args, [](const auto & arg) {return arg.key == "destination";});
  PlannedTask place = task;
  place.task = "PlaceObject";
  std::erase_if(place.args, [](const auto & arg) {return arg.key == "source";});
  return {{pick, {route.start, route.start}, {}}, {place, {route.end, route.end}, {}}};
}

/// Empty if they are too many.
[[nodiscard]] std::vector<Step> stepsOf(const Plan & orders, const std::vector<Route> & routes)
{
  std::vector<Step> steps;
  for (std::size_t i = 0; i < orders.size(); ++i) {
    std::ranges::move(split(orders[i], routes[i]), std::back_inserter(steps));
  }
  if (steps.size() > kMaxSteps) {
    return {};
  }
  for (std::size_t i = 0; i < steps.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      steps[i].before[j] = steps[i].task.command_id == steps[j].task.command_id ||
        dependOnEachOther(steps[i], steps[j]);
    }
  }
  return steps;
}

/// Tries every way, in the order that she heard the Tasks, and leaves the ones that are
/// already longer than the best.
class Search
{
public:
  Search(const std::vector<Step> & steps, Point home)
  : m_steps{steps},
    m_home{home}
  {
    visit(home, 0.0);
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
      const auto start = step.route.start.position.value_or(here);
      const auto end = step.route.end.position.value_or(start);
      const auto held = m_held;
      hold(step.task);
      m_done.set(i);
      m_way.push_back(i);
      visit(end, metres + distance(here, start) + distance(start, end));
      m_way.pop_back();
      m_done.reset(i);
      m_held = held;
    }
  }

  [[nodiscard]] static double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}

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

Plan schedule(const Plan & orders, const std::vector<Route> & routes, Point home)
{
  if (routes.size() != orders.size()) {
    throw std::invalid_argument{"schedule: a route for each Task"};
  }
  const auto steps = stepsOf(orders, routes);
  const Search search{steps, home};
  if (search.best().empty()) {
    return orders;
  }
  Plan plan;
  for (const auto i : search.best()) {
    const auto & task = steps[i].task;
    const bool isSecondHalf = !plan.empty() && task.task == "PlaceObject" &&
      plan.back().task == "PickObject" && plan.back().command_id == task.command_id &&
      valueOf(plan.back(), "object") == valueOf(task, "object");
    if (isSecondHalf) {  // with nothing in between, it is a BringObject again
      plan.back().task = "BringObject";
      std::ranges::copy_if(
        task.args, std::back_inserter(plan.back().args),
        [](const auto & arg) {return arg.key == "destination";});
    } else {
      plan.push_back(task);
    }
  }
  return plan;
}

}  // namespace justina_executive
