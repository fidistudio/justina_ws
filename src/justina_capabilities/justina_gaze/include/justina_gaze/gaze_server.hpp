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

#ifndef JUSTINA_GAZE__GAZE_SERVER_HPP_
#define JUSTINA_GAZE__GAZE_SERVER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "justina_gaze/head_commander.hpp"
#include "justina_gaze/target_source.hpp"
#include "justina_interfaces/action/gaze.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace justina_gaze
{

/// The Gaze Skill: only owner of the head, it serves the Gaze action (/gaze).
///
/// One Goal at a time: a new one replaces it if its priority is equal or
/// higher and is rejected otherwise. Each mode is a TargetSource; a timer asks
/// the current one where to look and HeadCommander moves the head there.
///
/// After a Goal succeeds the head keeps looking there for hold_time_s, so the
/// Task can use the camera; with no new Goal it goes back to the idle pose.
/// Any other end goes back at once.
///
/// Everything runs in one thread (a SingleThreadedExecutor), without locks.
class GazeServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit GazeServer(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  using Gaze = justina_interfaces::action::Gaze;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Gaze>;

  [[nodiscard]] HeadConfig readHeadConfig() const;
  [[nodiscard]] rclcpp::Duration seconds(const std::string & parameter) const;
  [[nodiscard]] bool waitForController() const;
  void release();

  [[nodiscard]] rclcpp_action::GoalResponse onGoal(const Gaze::Goal & goal) const;
  void onAccepted(std::shared_ptr<GoalHandle> goal);
  [[nodiscard]] std::unique_ptr<TargetSource> makeSource(const Gaze::Goal & goal) const;

  void tick();
  void updateGoal(TargetStatus status, const rclcpp::Time & now);
  void look(std::unique_ptr<TargetSource> source);
  void lookIdle();
  [[nodiscard]] static std::shared_ptr<Gaze::Result> makeResult(std::uint8_t code);

  HeadLimits m_limits;
  Observations m_observations;
  std::unique_ptr<tf2_ros::Buffer> m_tf;
  std::unique_ptr<tf2_ros::TransformListener> m_tfListener;
  std::unique_ptr<HeadCommander> m_head;
  std::unique_ptr<TargetSource> m_source;
  std::shared_ptr<GoalHandle> m_goal;       // null: idle, or holding the last target
  std::optional<rclcpp::Time> m_holdUntil;  // when to go back to idle

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr m_planSubscription;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometrySubscription;
  rclcpp::Subscription<justina_interfaces::msg::PersonArray>::SharedPtr m_peopleSubscription;
  rclcpp_action::Server<Gaze>::SharedPtr m_server;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_gaze

#endif  // JUSTINA_GAZE__GAZE_SERVER_HPP_
