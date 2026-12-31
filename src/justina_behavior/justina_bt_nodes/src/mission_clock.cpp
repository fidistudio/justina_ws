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

#include "justina_bt_nodes/mission_clock.hpp"

#include <string>
#include <utility>

#include "rclcpp/logging.hpp"

namespace justina_bt_nodes
{

StartClock::StartClock(
  const std::string & name, const BT::NodeConfig & config, rclcpp::Clock::SharedPtr clock)
: BT::SyncActionNode{name, config}, m_clock{std::move(clock)}
{
}

BT::PortsList StartClock::providedPorts()
{
  return {
    BT::InputPort<double>("minutes", "What the test takes"),
    BT::OutputPort<double>("deadline", "When it ends, for HasTime"),
  };
}

BT::NodeStatus StartClock::tick()
{
  const auto minutes = getInput<double>("minutes");
  if (!minutes) {
    throw BT::RuntimeError{"StartClock: ", minutes.error()};
  }
  setOutput("deadline", m_clock->now().seconds() + 60.0 * *minutes);
  return BT::NodeStatus::SUCCESS;
}

HasTime::HasTime(
  const std::string & name, const BT::NodeConfig & config, rclcpp::Clock::SharedPtr clock)
: BT::ConditionNode{name, config}, m_clock{std::move(clock)}
{
}

BT::PortsList HasTime::providedPorts()
{
  return {
    BT::InputPort<double>("deadline", "From StartClock"),
    BT::InputPort<double>("seconds", "What the next step takes"),
  };
}

BT::NodeStatus HasTime::tick()
{
  const auto deadline = getInput<double>("deadline");
  const auto seconds = getInput<double>("seconds");
  if (!deadline || !seconds) {
    throw BT::RuntimeError{"HasTime: it needs a deadline and the seconds of the next step"};
  }
  const double left = *deadline - m_clock->now().seconds();
  RCLCPP_INFO(rclcpp::get_logger("executive"), "%s: %.0f s left", name().c_str(), left);
  return left >= *seconds ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
