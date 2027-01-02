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

#include "justina_navigation/adjust_base.hpp"

#include <format>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

#include "action_msgs/msg/goal_status.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"

namespace justina_navigation
{

namespace
{

using nav2_behaviors::ResultStatus;
using nav2_behaviors::Status;
using Result = AdjustBase::Action::Result;

constexpr double kCheckStep{0.02};         // m between the poses where the robot has to fit
constexpr double kTimeToSpare{3.0};        // s
constexpr double kNavigationEnds{0.5};     // s for the end of the last goal of Nav2 to arrive

[[nodiscard]] Pose2d toPose2d(const geometry_msgs::msg::Pose & pose)
{
  return {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
}

[[nodiscard]] ResultStatus failure(std::uint16_t code, std::string message)
{
  return {Status::FAILED, code, std::move(message)};
}

[[nodiscard]] bool isActive(const action_msgs::msg::GoalStatus & goal)
{
  using action_msgs::msg::GoalStatus;
  return goal.status == GoalStatus::STATUS_ACCEPTED ||
         goal.status == GoalStatus::STATUS_EXECUTING ||
         goal.status == GoalStatus::STATUS_CANCELING;
}

}  // namespace

void AdjustBase::onConfigure()
{
  const auto node = node_.lock();
  const auto read = [&](const std::string & name, double byDefault) {
      return node->declare_or_get_parameter(behavior_name_ + "." + name, byDefault);
    };
  m_maxDistance = read("max_distance", 0.30);
  m_maxTurn = read("max_turn", 1.0);
  m_maxSpeed = read("max_speed", 0.10);
  m_maxTurningSpeed = read("max_turning_speed", 0.3);
  m_follower.emplace(FollowerLimits{
      .speed = m_maxSpeed, .turningSpeed = m_maxTurningSpeed,
      .distanceTolerance = read("distance_tolerance", 0.01),
      .turnTolerance = read("turn_tolerance", 0.03)});

  m_navigationStatus = node->create_subscription<GoalStatusArray>(
    "navigate_to_pose/_action/status",
    [this](const GoalStatusArray::ConstSharedPtr & goals) {
      m_isNavigating = std::ranges::any_of(goals->status_list, isActive);
    },
    nav2::qos::LatchedSubscriptionQoS{1});
}

void AdjustBase::onCleanup()
{
  m_navigationStatus.reset();
}

ResultStatus AdjustBase::onRun(std::shared_ptr<const Action::Goal> command)
{
  auto target = command->target;
  target.header.stamp = rclcpp::Time{};  // the latest transform
  geometry_msgs::msg::PoseStamped local;
  const auto robot = findRobot();
  if (!robot ||
    !nav2_util::transformPoseInTargetFrame(target, local, *tf_, local_frame_, transform_tolerance_))
  {
    return failure(Result::TF_ERROR, "it does not know where the robot or the target is");
  }
  m_target = toPose2d(local.pose);

  const double distance = distanceBetween(*robot, m_target);
  const double turn = std::abs(turnBetween(*robot, m_target));
  if (distance > m_maxDistance || turn > m_maxTurn) {
    return failure(
      Result::TOO_FAR, std::format("the target is {:.2f} m and {:.2f} rad away", distance, turn));
  }
  m_start = clock_->now();
  m_timeAllowed = rclcpp::Duration::from_seconds(
    2.0 * std::max(distance / m_maxSpeed, turn / m_maxTurningSpeed) + kTimeToSpare);
  m_isMoving = false;
  return {Status::SUCCEEDED, Result::NONE, ""};
}

ResultStatus AdjustBase::onCycleUpdate()
{
  const rclcpp::Duration elapsed = clock_->now() - m_start;
  if (m_isNavigating) {
    if (m_isMoving || elapsed.seconds() > kNavigationEnds) {
      return failure(Result::NAVIGATING, "Nav2 has a goal");
    }
    return {Status::RUNNING, Result::NONE, ""};
  }
  const auto robot = findRobot();
  if (!robot) {
    return failure(Result::TF_ERROR, "it does not know where the robot is");
  }
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->distance_remaining = static_cast<float>(distanceBetween(*robot, m_target));
  action_server_->publish_feedback(feedback);

  if (m_follower->isThere(*robot, m_target)) {
    stopRobot();
    return {Status::SUCCEEDED, Result::NONE, ""};
  }
  if (elapsed > m_timeAllowed) {
    return failure(
      Result::TIMEOUT,
      std::format("the base stopped {:.2f} m before", distanceBetween(*robot, m_target)));
  }
  if (!isWayFree(*robot, m_target)) {
    return failure(Result::BLOCKED, "there is something on the way");
  }
  m_isMoving = true;
  publish(m_follower->velocityTo(*robot, m_target));
  return {Status::RUNNING, Result::NONE, ""};
}

std::optional<Pose2d> AdjustBase::findRobot() const
{
  geometry_msgs::msg::PoseStamped pose;
  if (!nav2_util::getCurrentPose(
      pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_))
  {
    return std::nullopt;
  }
  return toPose2d(pose.pose);
}

bool AdjustBase::isWayFree(const Pose2d & from, const Pose2d & to) const
{
  const double distance = distanceBetween(from, to);
  const int steps = std::max(1, static_cast<int>(std::ceil(distance / kCheckStep)));
  const double turn = turnBetween(from, to);
  for (int i = 1; i <= steps; ++i) {
    const double part = static_cast<double>(i) / steps;
    geometry_msgs::msg::Pose pose;
    pose.position.x = std::lerp(from.x, to.x, part);
    pose.position.y = std::lerp(from.y, to.y, part);
    pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(from.yaw + part * turn);
    // The first one brings the latest costmap; the rest use the same.
    if (!local_collision_checker_->isCollisionFree(pose, i == 1)) {
      return false;
    }
  }
  return true;
}

void AdjustBase::publish(const Velocity2d & velocity)
{
  auto command = std::make_unique<geometry_msgs::msg::TwistStamped>();
  command->header.stamp = clock_->now();
  command->header.frame_id = robot_base_frame_;
  command->twist.linear.x = velocity.x;
  command->twist.linear.y = velocity.y;
  command->twist.angular.z = velocity.yaw;
  vel_pub_->publish(std::move(command));
}

}  // namespace justina_navigation

PLUGINLIB_EXPORT_CLASS(justina_navigation::AdjustBase, nav2_core::Behavior)
