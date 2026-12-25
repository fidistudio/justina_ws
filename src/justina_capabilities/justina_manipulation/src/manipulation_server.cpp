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

#include "justina_manipulation/manipulation_server.hpp"

#include <chrono>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::Arm;
using justina_interfaces::msg::ManipulationOutcome;

[[nodiscard]] double getPositive(
  const rclcpp_lifecycle::LifecycleNode & node, const std::string & name)
{
  const double value = node.get_parameter(name).as_double();
  if (!(value > 0.0)) {
    throw std::invalid_argument{name + " must be positive"};
  }
  return value;
}

[[nodiscard]] Side toSide(const Arm & arm)
{
  switch (arm.value) {
    case Arm::LEFT:
      return Side::Left;
    case Arm::RIGHT:
      return Side::Right;
    default:
      return Side::Both;
  }
}

}  // namespace

ManipulationServer::ManipulationServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode{"manipulation", options}
{
  declare_parameter("poses_file", "");
  declare_parameter("planning_time_s", 2.0);
  declare_parameter("velocity_scaling", 1.0);
  declare_parameter("motion_timeout_s", 40.0);
  declare_parameter("move_group_timeout_s", 30.0);
}

ManipulationServer::CallbackReturn ManipulationServer::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  try {
    m_poses.emplace(get_parameter("poses_file").as_string());
    m_arms = std::make_unique<ArmController>(
      *this, ArmConfig{
        .planningTime = getPositive(*this, "planning_time_s"),
        .velocityScaling = getPositive(*this, "velocity_scaling"),
        .motionTimeout = std::chrono::duration<double>{getPositive(*this, "motion_timeout_s")}});
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "cannot configure: %s", error.what());
    release();
    return CallbackReturn::FAILURE;
  }

  m_server = rclcpp_action::create_server<MoveToNamedPose>(
    this, "~/move_to_named_pose",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveToNamedPose::Goal> goal) {
      return onGoal(*goal);
    },
    [](const std::shared_ptr<GoalHandle> &) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<GoalHandle> & goal) {onAccepted(goal);});
  return CallbackReturn::SUCCESS;
}

ManipulationServer::CallbackReturn ManipulationServer::on_activate(
  const rclcpp_lifecycle::State & state)
{
  const std::chrono::duration<double> timeout{get_parameter("move_group_timeout_s").as_double()};
  if (!m_arms->waitForMoveIt(timeout)) {
    RCLCPP_ERROR(get_logger(), "move_group is not running (justina_moveit_config)");
    return CallbackReturn::FAILURE;
  }
  m_isActive = true;
  return LifecycleNode::on_activate(state);
}

ManipulationServer::CallbackReturn ManipulationServer::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  m_isActive = false;
  stopWorker();
  return LifecycleNode::on_deactivate(state);
}

ManipulationServer::CallbackReturn ManipulationServer::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

ManipulationServer::CallbackReturn ManipulationServer::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  m_isActive = false;
  stopWorker();
  release();
  return CallbackReturn::SUCCESS;
}

void ManipulationServer::stopWorker()
{
  if (m_worker.joinable()) {
    m_worker.request_stop();
    m_worker.join();
  }
}

void ManipulationServer::release()
{
  m_server.reset();
  m_arms.reset();
  m_poses.reset();
}

std::optional<JointTarget> ManipulationServer::findTarget(const MoveToNamedPose::Goal & goal) const
{
  return m_poses->find(goal.name, toSide(goal.arm));
}

rclcpp_action::GoalResponse ManipulationServer::onGoal(const MoveToNamedPose::Goal & goal) const
{
  if (!m_isActive) {
    RCLCPP_WARN(get_logger(), "Goal rejected: the Skill is not active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!findTarget(goal)) {
    RCLCPP_WARN(
      get_logger(), "Goal rejected: poses.yaml has no pose '%s' for that arm", goal.name.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void ManipulationServer::onAccepted(const std::shared_ptr<GoalHandle> & goal)
{
  if (m_isBusy.exchange(true)) {
    auto result = std::make_shared<MoveToNamedPose::Result>();
    result->outcome.code = ManipulationOutcome::ARM_BUSY;
    result->outcome.message = "another motion is running";
    goal->succeed(result);  // an answer for the Task, not a failure of the Skill
    return;
  }
  m_worker = std::jthread{[this, goal](const std::stop_token & stop) {execute(goal, stop);}};
}

void ManipulationServer::execute(
  const std::shared_ptr<GoalHandle> & goal, const std::stop_token & stop)
{
  auto result = std::make_shared<MoveToNamedPose::Result>();
  result->outcome = m_arms->moveTo(
    findTarget(*goal->get_goal()).value(),
    [&goal, &stop] {return stop.stop_requested() || goal->is_canceling();});
  if (result->outcome.code != ManipulationOutcome::SUCCEEDED) {
    RCLCPP_WARN(
      get_logger(), "pose '%s': %s", goal->get_goal()->name.c_str(),
      result->outcome.message.c_str());
  }

  // Free before the result: whoever gets it may send the next Goal at once.
  // That Goal replaces this thread and asks it to stop, so look at stop first.
  const bool isDeactivating = stop.stop_requested();
  m_isBusy = false;
  if (goal->is_canceling()) {
    goal->canceled(result);
  } else if (isDeactivating) {
    goal->abort(result);
  } else {
    goal->succeed(result);
  }
}

}  // namespace justina_manipulation

RCLCPP_COMPONENTS_REGISTER_NODE(justina_manipulation::ManipulationServer)
