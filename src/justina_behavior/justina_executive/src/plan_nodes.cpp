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

#include "justina_executive/plan_nodes.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "justina_executive/plan_amender.hpp"
#include "justina_executive/plan_narrator.hpp"
#include "justina_executive/plan_scheduler.hpp"
#include "justina_interfaces/action/interpret.hpp"
#include "justina_interfaces/msg/param_patch.hpp"
#include "rclcpp/logging.hpp"

namespace justina_executive
{

namespace
{

using InterpretResult = justina_interfaces::action::Interpret::Result;

/// The code of AmendOrders when the change may be for several orders. Interpret has none.
constexpr std::uint8_t kWhichOrder{6};

constexpr const char * kNothingToDo{
  "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Plan\"><AlwaysSuccess/></BehaviorTree></root>"};

[[nodiscard]] rclcpp::Logger logger()
{
  return rclcpp::get_logger("executive.plan");
}

/// What CompilePlan and AmendPlan write.
[[nodiscard]] BT::PortsList compiledPorts()
{
  return {
    BT::OutputPort<std::string>("checks", "For RunPlan, before asking if the plan is right"),
    BT::OutputPort<std::string>("tree", "For RunPlan"),
    BT::OutputPort<std::string>("summary", "The plan in words, for Say"),
    BT::OutputPort<std::uint8_t>("code", "Interpret result code: 1 UNSUPPORTED, 3 PARSE_ERROR"),
    BT::OutputPort<std::string>("explanation", "What she cannot do"),
  };
}

/// Reads "1;3;".
template<typename Number>
[[nodiscard]] std::set<Number> parseNumbers(const std::string & text)
{
  std::set<Number> numbers;
  std::istringstream entries{text};
  for (std::string entry; std::getline(entries, entry, ';'); ) {
    numbers.insert(static_cast<Number>(std::stoul(entry)));
  }
  return numbers;
}

/// Writes the trees of a plan and the summary of its order, or why it cannot be done.
[[nodiscard]] bool writeTrees(
  BT::TreeNode & node, const std::variant<CompiledPlan, PlanError> & compiled,
  const Plan & order, const TaskCatalog & catalog)
{
  if (const auto * error = std::get_if<PlanError>(&compiled)) {
    std::string reason = error->reason;
    std::ranges::replace(reason, '_', ' ');
    RCLCPP_WARN(logger(), "the plan cannot be done: %s", reason.c_str());
    const bool isImpossible = error->kind == PlanError::Kind::Impossible;
    node.setOutput(
      "code", isImpossible ? InterpretResult::UNSUPPORTED : InterpretResult::PARSE_ERROR);
    node.setOutput("explanation", reason);
    return false;
  }
  const auto summary = narratePlan(order, catalog);
  RCLCPP_INFO(logger(), "plan: %s", summary.c_str());
  const auto & trees = std::get<CompiledPlan>(compiled);
  node.setOutput("checks", trees.checks);
  node.setOutput("tree", trees.plan);
  node.setOutput("summary", summary);
  return true;
}

}  // namespace

CompilePlan::CompilePlan(
  const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler)
: BT::SyncActionNode(name, config),
  m_compiler{compiler}
{
}

BT::PortsList CompilePlan::providedPorts()
{
  auto ports = compiledPorts();
  ports.insert(BT::BidirectionalPort<Plan>("plan", "From Interpret"));
  return ports;
}

BT::NodeStatus CompilePlan::tick()
{
  const auto written = getInput<Plan>("plan");
  if (!written) {
    throw BT::RuntimeError{"CompilePlan: ", written.error()};
  }
  const auto plan = withoutRepeatedSearches(*written, m_compiler.catalog());
  if (!writeTrees(*this, m_compiler.compile(plan), plan, m_compiler.catalog())) {
    return BT::NodeStatus::FAILURE;
  }
  setOutput("plan", plan);
  return BT::NodeStatus::SUCCESS;
}

AmendPlan::AmendPlan(
  const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler)
: BT::SyncActionNode(name, config),
  m_compiler{compiler}
{
}

BT::PortsList AmendPlan::providedPorts()
{
  auto ports = compiledPorts();
  ports.insert(
    {
      BT::InputPort<Plan>("plan", "The order, from CompilePlan"),
      BT::InputPort<justina_interfaces::msg::ParamPatch>("patch", "From Interpret"),
      BT::InputPort<int>("step", "{@step}", "The Task that was running"),
      BT::InputPort<std::string>("taken", "{@taken}", "What she took, from TakeObject"),
      BT::OutputPort<std::string>("leftover", "What she has to put back"),
      BT::OutputPort<std::string>("leftover_place", "Where it was"),
    });
  return ports;
}

BT::NodeStatus AmendPlan::tick()
{
  const auto plan = getInput<Plan>("plan");
  const auto step = getInput<int>("step");
  const auto taken = getInput<std::string>("taken");
  if (!plan || !step || !taken) {
    throw BT::RuntimeError{"AmendPlan: it needs a plan, a step and what she took"};
  }
  const auto patch = getInput<justina_interfaces::msg::ParamPatch>("patch");
  const auto amendment = amendPlan(
    *plan, {.step = static_cast<std::size_t>(*step), .taken = parseTaken(*taken)},
    patch ? std::optional{*patch} : std::nullopt, m_compiler.catalog());
  if (amendment.rest.empty()) {  // it was over when somebody called
    setOutput("checks", std::string{kNothingToDo});
    setOutput("tree", std::string{kNothingToDo});
    setOutput("summary", narratePlan(amendment.order, m_compiler.catalog()));
  } else {
    const auto compiled =
      m_compiler.compile(amendment.rest, amendment.steps, amendment.order.size());
    if (!writeTrees(*this, compiled, amendment.order, m_compiler.catalog())) {
      return BT::NodeStatus::FAILURE;
    }
  }
  const auto leftover = amendment.leftover.value_or(TakenObject{});
  setOutput("leftover", leftover.id);
  setOutput("leftover_place", leftover.from);
  return BT::NodeStatus::SUCCESS;
}

AmendOrders::AmendOrders(
  const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler)
: BT::SyncActionNode(name, config),
  m_compiler{compiler}
{
}

BT::PortsList AmendOrders::providedPorts()
{
  auto ports = compiledPorts();
  ports.insert(
    {
      BT::InputPort<Plan>("orders", "From AddOrder"),
      BT::InputPort<justina_interfaces::msg::ParamPatch>("patch", "From Interpret"),
      BT::InputPort<std::string>("done", "{@done}", "The Tasks that are over"),
      BT::InputPort<std::string>("lost", "{@lost}", "The orders that she left"),
      BT::InputPort<std::string>("taken", "{@taken}", "What she took, from TakeObject"),
      BT::OutputPort<Plan>("amended", "The orders with the change"),
      BT::OutputPort<std::vector<PendingTask>>("pending", "What is left of them"),
    });
  return ports;
}

BT::NodeStatus AmendOrders::tick()
{
  const auto orders = getInput<Plan>("orders");
  const auto done = getInput<std::string>("done");
  const auto lost = getInput<std::string>("lost");
  const auto taken = getInput<std::string>("taken");
  if (!orders || !done || !lost || !taken) {
    throw BT::RuntimeError{"AmendOrders: it needs the orders and how far she got"};
  }
  const auto patch = getInput<justina_interfaces::msg::ParamPatch>("patch");
  auto amendment = amendOrders(
    *orders, {
      .done = parseNumbers<std::size_t>(*done),
      .lost = parseNumbers<std::uint32_t>(*lost), .taken = parseTaken(*taken)},
    patch ? std::optional{*patch} : std::nullopt, m_compiler.catalog());
  if (patch) {
    const auto & changed = amendment.changed;
    if (amendment.isAmbiguous) {
      setOutput("code", kWhichOrder);
      return BT::NodeStatus::FAILURE;
    }
    if (changed.order.empty()) {  // no order that is left has the old value
      setOutput("code", InterpretResult::PARSE_ERROR);
      return BT::NodeStatus::FAILURE;
    }
    if (changed.rest.empty()) {
      setOutput("checks", std::string{kNothingToDo});
      setOutput("summary", narratePlan(changed.order, m_compiler.catalog()));
    } else {
      const auto compiled = m_compiler.compile(changed.rest);
      if (!writeTrees(*this, compiled, changed.order, m_compiler.catalog())) {
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  setOutput("amended", std::move(amendment.orders));
  setOutput("pending", std::move(amendment.pending));
  return BT::NodeStatus::SUCCESS;
}

AddOrder::AddOrder(
  const std::string & name, const BT::NodeConfig & config, const TaskCatalog & catalog)
: BT::SyncActionNode(name, config),
  m_catalog{catalog}
{
}

BT::PortsList AddOrder::providedPorts()
{
  return {
    BT::InputPort<Plan>("plan", "From CompilePlan"),
    BT::BidirectionalPort<int>("count", "How many orders there are; with 0 it starts again"),
    BT::BidirectionalPort<Plan>("orders", "The Tasks of all of them"),
  };
}

BT::NodeStatus AddOrder::tick()
{
  const auto plan = getInput<Plan>("plan");
  const auto count = getInput<int>("count");
  if (!plan || !count) {
    throw BT::RuntimeError{"AddOrder: it needs a plan and how many orders there are"};
  }
  auto orders = *count == 0 ? Plan{} : getInput<Plan>("orders").value();
  addOrder(orders, *plan, m_catalog);
  setOutput("orders", std::move(orders));
  setOutput("count", *count + 1);
  return BT::NodeStatus::SUCCESS;
}

ReadTask::ReadTask(
  const std::string & name, const BT::NodeConfig & config, const TaskCatalog & catalog)
: BT::SyncActionNode(name, config),
  m_catalog{catalog}
{
}

BT::PortsList ReadTask::providedPorts()
{
  return {
    BT::InputPort<std::vector<PendingTask>>("pending", "From AmendOrders"),
    BT::InputPort<int>("index", "Which of them, from 0"),
    BT::OutputPort<std::string>("object", "What it takes or looks for"),
    BT::OutputPort<std::string>("from", "Where it starts"),
    BT::OutputPort<std::string>("to", "Where it ends, if it is another place"),
  };
}

BT::NodeStatus ReadTask::tick()
{
  const auto pending = getInput<std::vector<PendingTask>>("pending");
  const auto index = getInput<std::size_t>("index");
  if (!pending || !index) {
    throw BT::RuntimeError{"ReadTask: it needs the Tasks and an index"};
  }
  if (*index >= pending->size()) {
    return BT::NodeStatus::FAILURE;
  }
  const auto & task = (*pending)[*index].task;
  const auto valueOf = [&task](std::string_view name) {
      const auto arg = std::ranges::find_if(
        task.args, [name](const auto & candidate) {return candidate.key == name;});
      return arg == task.args.end() ? std::string{} : arg->value;
    };
  // The first place of the catalog is where a Task starts, and the last one, where it ends.
  std::vector<std::string> places;
  for (const auto & arg : m_catalog.find(task.task)->args) {
    if (arg.kind == "location") {
      places.push_back(valueOf(arg.name));
    }
  }
  setOutput("object", valueOf("object"));
  setOutput("from", places.empty() ? "" : places.front());
  setOutput("to", places.size() < 2 ? "" : places.back());
  return BT::NodeStatus::SUCCESS;
}

BT::PortsList AddRoute::providedPorts()
{
  return {
    BT::InputPort<int>("index", "Which Task, from 0; with 0 it starts again"),
    BT::InputPort<std::string>("from", "Where it starts; empty if nobody knows"),
    BT::InputPort<geometry_msgs::msg::PoseStamped>("start", "Where she stands there"),
    BT::InputPort<std::string>("to", "Where it ends; empty if it is the same place"),
    BT::InputPort<geometry_msgs::msg::PoseStamped>("end", "Where she stands there"),
    BT::BidirectionalPort<std::vector<Route>>("routes", "One for each Task"),
  };
}

BT::NodeStatus AddRoute::tick()
{
  const auto index = getInput<int>("index");
  if (!index) {
    throw BT::RuntimeError{"AddRoute: ", index.error()};
  }
  const auto stopAt = [this](const std::string & place, const std::string & pose) {
      Stop stop{getInput<std::string>(place).value_or(""), std::nullopt};
      // Without a pose the port has nothing: ResolveLocation failed.
      if (const auto there = getInput<geometry_msgs::msg::PoseStamped>(pose)) {
        stop.position = Point{there->pose.position.x, there->pose.position.y};
      }
      return stop;
    };
  auto routes = *index == 0 ?
    std::vector<Route>{} : getInput<std::vector<Route>>("routes").value();
  const auto start = stopAt("from", "start");
  const auto end = stopAt("to", "end");
  routes.push_back({start, end.place.empty() ? start : end});
  setOutput("routes", std::move(routes));
  return BT::NodeStatus::SUCCESS;
}

ScheduleOrders::ScheduleOrders(
  const std::string & name, const BT::NodeConfig & config, const PlanCompiler & compiler)
: BT::SyncActionNode(name, config),
  m_compiler{compiler}
{
}

BT::PortsList ScheduleOrders::providedPorts()
{
  using geometry_msgs::msg::PoseStamped;
  return {
    BT::InputPort<Plan>("orders", "From AmendOrders"),
    BT::InputPort<std::vector<PendingTask>>("pending", "What is left of them, also from it"),
    BT::InputPort<std::vector<Route>>("routes", "From AddRoute"),
    BT::InputPort<PoseStamped>("start", "Where she is; without it, home"),
    BT::InputPort<PoseStamped>(
      "home", "Where she comes back to; without it, they stay as they were said"),
    BT::InputPort<std::string>("guided", "{@guided}", "Who comes with her, from GuidePerson"),
    BT::InputPort<int>("step", "{@step}", "The Task that was running"),
    BT::InputPort<double>("speed", 0.15, "m/s in a straight line, as driven in Gazebo"),
    BT::OutputPort<std::string>("tree", "For RunPlan"),
  };
}

BT::NodeStatus ScheduleOrders::tick()
{
  const auto orders = getInput<Plan>("orders");
  auto pending = getInput<std::vector<PendingTask>>("pending");
  const auto speed = getInput<double>("speed");
  if (!orders || !pending || !speed || !(*speed > 0.0)) {
    throw BT::RuntimeError{"ScheduleOrders: it needs the orders, what is left and a speed"};
  }
  const auto pointOf = [this](const std::string & port) -> std::optional<Point> {
      const auto pose = getInput<geometry_msgs::msg::PoseStamped>(port);
      if (!pose) {
        return std::nullopt;
      }
      return Point{pose->pose.position.x, pose->pose.position.y};
    };
  const auto home = pointOf("home");
  if (!pending->empty() && home) {
    // Nobody waits in the middle of the arena while she does something else.
    const bool isGuiding = !getInput<std::string>("guided").value_or("").empty();
    pending = schedule(
      *pending, getInput<std::vector<Route>>("routes").value(),
      {.start = pointOf("start").value_or(*home), .home = *home},
      isGuiding ? std::optional{getInput<std::size_t>("step").value()} : std::nullopt);
  }
  Plan plan;
  std::ranges::transform(*pending, std::back_inserter(plan), &PendingTask::task);
  RCLCPP_INFO(
    logger(), "orders together: %s", narratePlan(plan, m_compiler.catalog()).c_str());
  setOutput("tree", m_compiler.compileTogether(*orders, *pending, *speed));
  return BT::NodeStatus::SUCCESS;
}

BT::PortsList NextReport::providedPorts()
{
  return {
    BT::BidirectionalPort<std::string>("reports", "{@reports}", "Those that are left"),
    BT::OutputPort<std::string>("template_key", "For Say; empty if it is a question"),
    BT::OutputPort<std::string>("content", "The slots for Say, or the question"),
  };
}

BT::NodeStatus NextReport::tick()
{
  const auto reports = getInput<std::string>("reports").value();
  const auto key = reports.find('>');
  const auto end = reports.find('|');
  if (key == std::string::npos || end == std::string::npos) {
    return BT::NodeStatus::FAILURE;
  }
  setOutput("template_key", reports.substr(0, key));
  setOutput("content", reports.substr(key + 1, end - key - 1));
  setOutput("reports", reports.substr(end + 1));
  return BT::NodeStatus::SUCCESS;
}

RunPlan::RunPlan(
  const std::string & name, const BT::NodeConfig & config, BT::BehaviorTreeFactory & factory)
: BT::StatefulActionNode(name, config),
  m_factory{factory}
{
}

BT::PortsList RunPlan::providedPorts()
{
  return {BT::InputPort<std::string>("tree", "XML from CompilePlan")};
}

BT::NodeStatus RunPlan::onStart()
{
  const auto xml = getInput<std::string>("tree");
  if (!xml) {
    throw BT::RuntimeError{"RunPlan: ", xml.error()};
  }
  // Its parent is the mission, so {@operator} means the same in both.
  m_tree = m_factory.createTreeFromText(*xml, BT::Blackboard::create(config().blackboard));
  return onRunning();
}

BT::NodeStatus RunPlan::onRunning()
{
  const auto status = m_tree->tickOnce();
  if (status != BT::NodeStatus::RUNNING) {
    m_tree.reset();
  }
  return status;
}

void RunPlan::onHalted()
{
  m_tree->haltTree();
  m_tree.reset();
}

void setPlanEntries(BT::Blackboard & blackboard)
{
  blackboard.set("step", 0);
  blackboard.set("taken", std::string{});
  blackboard.set("guided", std::string{});
  blackboard.set("is_handling", false);
  blackboard.set("done", std::string{});
  blackboard.set("lost", std::string{});
  blackboard.set("is_together", false);
  blackboard.set("reports", std::string{});
}

void registerPlanNodes(BT::BehaviorTreeFactory & factory, const PlanCompiler & compiler)
{
  factory.registerNodeType<CompilePlan>("CompilePlan", std::cref(compiler));
  factory.registerNodeType<AmendPlan>("AmendPlan", std::cref(compiler));
  factory.registerNodeType<AmendOrders>("AmendOrders", std::cref(compiler));
  factory.registerNodeType<AddOrder>("AddOrder", std::cref(compiler.catalog()));
  factory.registerNodeType<ReadTask>("ReadTask", std::cref(compiler.catalog()));
  factory.registerNodeType<AddRoute>("AddRoute");
  factory.registerNodeType<ScheduleOrders>("ScheduleOrders", std::cref(compiler));
  factory.registerNodeType<NextReport>("NextReport");
  factory.registerNodeType<RunPlan>("RunPlan", std::ref(factory));
}

}  // namespace justina_executive
