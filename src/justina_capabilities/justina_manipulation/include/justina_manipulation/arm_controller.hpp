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

#ifndef JUSTINA_MANIPULATION__ARM_CONTROLLER_HPP_
#define JUSTINA_MANIPULATION__ARM_CONTROLLER_HPP_

#include <chrono>
#include <functional>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace justina_manipulation
{

struct ArmConfig
{
  double planningTime{0.0};     // s that the planner may take
  double velocityScaling{0.0};  // (0, 1], of the limits of justina_moveit_config
  std::chrono::duration<double> motionTimeout{0.0};  // planning and moving, all together
};

/// The code of ManipulationOutcome for an error of MoveIt.
[[nodiscard]] justina_interfaces::msg::ManipulationOutcome toOutcome(
  const moveit_msgs::msg::MoveItErrorCodes & error);

/// Moves the arms and the torso with MoveIt: move_group plans a motion without
/// collisions and executes it on the trajectory controllers.
///
/// It talks to the action of move_group and not through MoveGroupInterface,
/// which only accepts an rclcpp::Node and this is a lifecycle node.
class ArmController
{
public:
  ArmController(rclcpp_lifecycle::LifecycleNode & node, ArmConfig config);

  /// Whether move_group answers before the timeout.
  [[nodiscard]] bool waitForMoveIt(std::chrono::duration<double> timeout) const;

  /// Blocks until the motion ends. It asks shouldStop while it waits and stops
  /// the arms when the answer is true. Call it outside the executor.
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome moveTo(
    const JointTarget & target, const std::function<bool()> & shouldStop);

private:
  using MoveGroup = moveit_msgs::action::MoveGroup;

  [[nodiscard]] MoveGroup::Goal makeGoal(const JointTarget & target) const;

  ArmConfig m_config;
  rclcpp::Clock::SharedPtr m_clock;  // that of the simulation in Gazebo
  // Not the default group of the node: a callback there may wait for a motion.
  rclcpp::CallbackGroup::SharedPtr m_callbackGroup;
  rclcpp_action::Client<MoveGroup>::SharedPtr m_moveGroup;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__ARM_CONTROLLER_HPP_
