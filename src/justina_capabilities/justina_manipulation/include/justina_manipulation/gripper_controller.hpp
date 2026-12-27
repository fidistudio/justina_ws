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

#ifndef JUSTINA_MANIPULATION__GRIPPER_CONTROLLER_HPP_
#define JUSTINA_MANIPULATION__GRIPPER_CONTROLLER_HPP_

#include <map>
#include <optional>
#include <string>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "justina_manipulation/calls.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace justina_manipulation
{

/// Opens and closes the grippers, with the position of the fingers only: if
/// they stop before closing, there is something between them.
class GripperController
{
public:
  explicit GripperController(rclcpp_lifecycle::LifecycleNode & node);

  /// Takes the fingers to an angle, 0 closed. False if they do not get there.
  [[nodiscard]] bool open(Side side, double angle, const ShouldStop & shouldStop);

  /// Closes until something stops the fingers, which keep pressing. Returns
  /// where they stopped, or std::nullopt if the gripper does not answer.
  [[nodiscard]] std::optional<double> close(Side side, const ShouldStop & shouldStop);

  /// Almost closes the empty gripper: the motor does not press the fingers. It
  /// does not wait: the arm may move meanwhile, and the next command replaces it.
  void rest(Side side);

private:
  using Command = control_msgs::action::ParallelGripperCommand;

  [[nodiscard]] Command::Result::SharedPtr move(
    Side side, double angle, const ShouldStop & shouldStop);

  rclcpp::Clock::SharedPtr m_clock;
  rclcpp::CallbackGroup::SharedPtr m_callbackGroup;
  std::map<Side, rclcpp_action::Client<Command>::SharedPtr> m_clients;
};

/// The joint of the finger that has the motor.
[[nodiscard]] std::string fingerJoint(Side side);

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__GRIPPER_CONTROLLER_HPP_
