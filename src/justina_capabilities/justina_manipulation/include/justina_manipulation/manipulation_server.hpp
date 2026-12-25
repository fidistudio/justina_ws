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

#ifndef JUSTINA_MANIPULATION__MANIPULATION_SERVER_HPP_
#define JUSTINA_MANIPULATION__MANIPULATION_SERVER_HPP_

#include <atomic>
#include <memory>
#include <optional>
#include <thread>

#include "justina_interfaces/action/move_to_named_pose.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace justina_manipulation
{

/// The Manipulation Skill (/manipulation): only owner of the arms, the
/// grippers and the torso. Today it serves /manipulation/move_to_named_pose;
/// the other Actions come with their own deliveries.
///
/// One Goal at a time: while the robot moves, another one ends with ARM_BUSY.
/// Canceling a Goal, or deactivating the node, stops the arms where they are.
///
/// A Goal runs in its own thread, so its steps read in order, and the executor
/// stays free for the cancels and the answers of MoveIt. It needs two threads
/// (MultiThreadedExecutor): on_deactivate waits for the arms to stop.
class ManipulationServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit ManipulationServer(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  using MoveToNamedPose = justina_interfaces::action::MoveToNamedPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveToNamedPose>;

  [[nodiscard]] std::optional<JointTarget> findTarget(const MoveToNamedPose::Goal & goal) const;
  [[nodiscard]] rclcpp_action::GoalResponse onGoal(const MoveToNamedPose::Goal & goal) const;
  void onAccepted(const std::shared_ptr<GoalHandle> & goal);
  void execute(const std::shared_ptr<GoalHandle> & goal, const std::stop_token & stop);
  void stopWorker();
  void release();

  bool m_isActive{false};
  std::atomic<bool> m_isBusy{false};
  std::optional<NamedPoses> m_poses;
  std::unique_ptr<ArmController> m_arms;
  rclcpp_action::Server<MoveToNamedPose>::SharedPtr m_server;
  std::jthread m_worker;  // last: it uses all of the above
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__MANIPULATION_SERVER_HPP_
