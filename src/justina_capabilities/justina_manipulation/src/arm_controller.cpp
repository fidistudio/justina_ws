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

#include "justina_manipulation/arm_controller.hpp"

#include <cstdint>
#include <future>
#include <string>
#include <tuple>
#include <utility>

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;
using moveit_msgs::msg::MoveItErrorCodes;
using namespace std::chrono_literals;

constexpr auto kPollPeriod = 20ms;
constexpr auto kAnswerTimeout = 5s;       // for move_group to accept a motion
constexpr auto kStopTimeout = 3s;         // for the arms to stop after a cancel
constexpr double kJointTolerance{0.0001};  // rad or m, of the plan and not of the motors

[[nodiscard]] ManipulationOutcome makeOutcome(std::uint8_t code, std::string message)
{
  ManipulationOutcome outcome;
  outcome.code = code;
  outcome.message = std::move(message);
  return outcome;
}

enum class WaitStatus { Ready, Stopped, TimedOut };

template<class Future>
[[nodiscard]] WaitStatus waitFor(
  const Future & future, rclcpp::Clock & clock, std::chrono::duration<double> timeout,
  const std::function<bool()> & shouldStop)
{
  const auto deadline = clock.now() + rclcpp::Duration{timeout};
  while (future.wait_for(kPollPeriod) != std::future_status::ready) {
    if (shouldStop()) {
      return WaitStatus::Stopped;
    }
    if (clock.now() >= deadline) {
      return WaitStatus::TimedOut;
    }
  }
  return WaitStatus::Ready;
}

}  // namespace

ManipulationOutcome toOutcome(const MoveItErrorCodes & error)
{
  switch (error.val) {
    case MoveItErrorCodes::SUCCESS:
      return makeOutcome(ManipulationOutcome::SUCCEEDED, "");
    case MoveItErrorCodes::NO_IK_SOLUTION:
      return makeOutcome(ManipulationOutcome::NO_IK, "the target is out of reach");
    case MoveItErrorCodes::START_STATE_IN_COLLISION:
      return makeOutcome(ManipulationOutcome::COLLISION, "the robot already touches something");
    case MoveItErrorCodes::GOAL_IN_COLLISION:
      return makeOutcome(ManipulationOutcome::COLLISION, "the target touches something");
    case MoveItErrorCodes::TIMED_OUT:
      return makeOutcome(ManipulationOutcome::TIMEOUT, "MoveIt ran out of time");
    case MoveItErrorCodes::PREEMPTED:
      return makeOutcome(ManipulationOutcome::PREEMPTED, "somebody else stopped the motion");
    case MoveItErrorCodes::CONTROL_FAILED:
      return makeOutcome(
        ManipulationOutcome::PLAN_FAILED, "the controllers did not follow the trajectory");
    default:
      return makeOutcome(
        ManipulationOutcome::PLAN_FAILED,
        "MoveIt error " + std::to_string(error.val) + ": " + error.message);
  }
}

ArmController::ArmController(rclcpp_lifecycle::LifecycleNode & node, ArmConfig config)
: m_config{config},
  m_clock{node.get_clock()},
  m_callbackGroup{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)},
  m_moveGroup{rclcpp_action::create_client<MoveGroup>(&node, "move_action", m_callbackGroup)}
{
}

bool ArmController::waitForMoveIt(std::chrono::duration<double> timeout) const
{
  return m_moveGroup->wait_for_action_server(timeout);
}

ManipulationOutcome ArmController::moveTo(
  const JointTarget & target, const std::function<bool()> & shouldStop)
{
  const auto never = [] {return false;};

  // Without the handle there is nothing to cancel, so a stop waits for it.
  auto goalFuture = m_moveGroup->async_send_goal(makeGoal(target));
  if (waitFor(goalFuture, *m_clock, kAnswerTimeout, never) != WaitStatus::Ready) {
    return makeOutcome(ManipulationOutcome::TIMEOUT, "move_group does not answer");
  }
  const auto goal = goalFuture.get();
  if (!goal) {
    return makeOutcome(ManipulationOutcome::PLAN_FAILED, "move_group rejected the motion");
  }

  const auto resultFuture = m_moveGroup->async_get_result(goal);
  const auto status = waitFor(resultFuture, *m_clock, m_config.motionTimeout, shouldStop);
  if (status == WaitStatus::Ready) {
    return toOutcome(resultFuture.get().result->error_code);
  }
  m_moveGroup->async_cancel_goal(goal);
  std::ignore = waitFor(resultFuture, *m_clock, kStopTimeout, never);
  return status == WaitStatus::Stopped ?
         makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
         makeOutcome(ManipulationOutcome::TIMEOUT, "the motion took too long");
}

ArmController::MoveGroup::Goal ArmController::makeGoal(const JointTarget & target) const
{
  moveit_msgs::msg::Constraints constraints;
  for (const auto & [joint, position] : target.positions) {
    auto & constraint = constraints.joint_constraints.emplace_back();
    constraint.joint_name = joint;
    constraint.position = position;
    constraint.tolerance_above = kJointTolerance;
    constraint.tolerance_below = kJointTolerance;
    constraint.weight = 1.0;
  }

  MoveGroup::Goal goal;
  goal.request.group_name = target.group;
  goal.request.goal_constraints = {constraints};
  goal.request.num_planning_attempts = 1;
  goal.request.allowed_planning_time = m_config.planningTime;
  goal.request.max_velocity_scaling_factor = m_config.velocityScaling;
  goal.request.max_acceleration_scaling_factor = 1.0;
  // Empty differences: start from where the robot is, in the scene as it is.
  goal.request.start_state.is_diff = true;
  goal.planning_options.planning_scene_diff.is_diff = true;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
  return goal;
}

}  // namespace justina_manipulation
