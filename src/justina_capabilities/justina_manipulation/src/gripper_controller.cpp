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

#include "justina_manipulation/gripper_controller.hpp"

#include <chrono>

namespace justina_manipulation
{

namespace
{

constexpr std::chrono::seconds kTimeout{8};

}  // namespace

std::string fingerJoint(Side side)
{
  return "gripper_" + toString(side) + "_left_finger_joint";
}

GripperController::GripperController(rclcpp_lifecycle::LifecycleNode & node)
: m_clock{node.get_clock()},
  m_callbackGroup{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)}
{
  for (const Side side : {Side::Left, Side::Right}) {
    m_clients[side] = rclcpp_action::create_client<Command>(
      &node, "gripper_" + toString(side) + "_controller/gripper_cmd", m_callbackGroup);
  }
}

bool GripperController::open(Side side, double angle, const ShouldStop & shouldStop)
{
  const auto result = move(side, angle, shouldStop);
  return result && result->reached_goal;
}

std::optional<double> GripperController::close(Side side, const ShouldStop & shouldStop)
{
  const auto result = move(side, 0.0, shouldStop);
  return result && !result->state.position.empty() ?
         std::optional{result->state.position[0]} : std::nullopt;
}

GripperController::Command::Result::SharedPtr GripperController::move(
  Side side, double angle, const ShouldStop & shouldStop)
{
  Command::Goal goal;
  goal.command.name = {fingerJoint(side)};
  goal.command.position = {angle};
  return callAction(*m_clients.at(side), goal, *m_clock, kTimeout, shouldStop).result;
}

}  // namespace justina_manipulation
