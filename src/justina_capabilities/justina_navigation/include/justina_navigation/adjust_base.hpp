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

#ifndef JUSTINA_NAVIGATION__ADJUST_BASE_HPP_
#define JUSTINA_NAVIGATION__ADJUST_BASE_HPP_

#include <atomic>
#include <memory>
#include <optional>

#include "action_msgs/msg/goal_status_array.hpp"
#include "justina_interfaces/action/adjust_base.hpp"
#include "justina_navigation/base_follower.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_navigation
{

/// Moves the base some centimetres in any direction, without turning to go there first.
///
/// Navigation keeps the front of the robot on its way, so a small correction to the side costs
/// two turns. This goes straight, for the arm to reach. It is a plugin of the behavior_server of
/// Nav2: its speed also goes through velocity_smoother and collision_monitor.
///
/// Navigation goes first: with a goal of NavigateToPose this does not start, and it stops if
/// one arrives.
class AdjustBase : public nav2_behaviors::TimedBehavior<justina_interfaces::action::AdjustBase>
{
public:
  using Action = justina_interfaces::action::AdjustBase;

  nav2_behaviors::ResultStatus onRun(std::shared_ptr<const Action::Goal> command) override;
  nav2_behaviors::ResultStatus onCycleUpdate() override;
  nav2_core::CostmapInfoType getResourceInfo() override
  {
    return nav2_core::CostmapInfoType::LOCAL;
  }

protected:
  void onConfigure() override;
  void onCleanup() override;

private:
  using GoalStatusArray = action_msgs::msg::GoalStatusArray;

  [[nodiscard]] std::optional<Pose2d> findRobot() const;
  /// Whether the robot fits all along the straight line from one pose to the other.
  [[nodiscard]] bool isWayFree(const Pose2d & from, const Pose2d & to) const;
  void publish(const Velocity2d & velocity);

  std::optional<BaseFollower> m_follower;
  double m_maxDistance{0.0};
  double m_maxTurn{0.0};
  double m_maxSpeed{0.0};
  double m_maxTurningSpeed{0.0};

  Pose2d m_target;  // in the local frame, which does not jump when the robot finds itself
  rclcpp::Time m_start;
  rclcpp::Duration m_timeAllowed{0, 0};
  bool m_isMoving{false};

  std::atomic<bool> m_isNavigating{false};  // the subscription writes it from another thread
  nav2::Subscription<GoalStatusArray>::SharedPtr m_navigationStatus;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__ADJUST_BASE_HPP_
