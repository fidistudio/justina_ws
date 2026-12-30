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
#include <string>
#include <thread>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "justina_interfaces/action/handover.hpp"
#include "justina_interfaces/action/move_to_named_pose.hpp"
#include "justina_interfaces/action/pick.hpp"
#include "justina_interfaces/action/place.hpp"
#include "justina_interfaces/msg/manipulation_status.hpp"
#include "justina_manipulation/arm_allocator.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/gripper_controller.hpp"
#include "justina_manipulation/handover.hpp"
#include "justina_manipulation/joint_reader.hpp"
#include "justina_manipulation/manipulation_config.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "justina_manipulation/pick.hpp"
#include "justina_manipulation/place.hpp"
#include "justina_manipulation/scene_editor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace justina_manipulation
{

/// The Manipulation Skill (/manipulation): only owner of the arms, the
/// grippers and the torso. It serves move_to_named_pose, pick, place and handover, all
/// under /manipulation; the other Actions come with their own deliveries.
/// /manipulation/status tells what each gripper holds.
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
  using PickAction = justina_interfaces::action::Pick;
  using PlaceAction = justina_interfaces::action::Place;
  using HandoverAction = justina_interfaces::action::Handover;
  using Outcome = justina_interfaces::msg::ManipulationOutcome;
  using Status = justina_interfaces::msg::ManipulationStatus;
  template<class ActionT>
  using GoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>;

  /// Serves an Action whose Goals the member function `work` does.
  template<class ActionT>
  [[nodiscard]] typename rclcpp_action::Server<ActionT>::SharedPtr serve(
    const std::string & name,
    Outcome (ManipulationServer::* work)(const GoalHandle<ActionT> &, const ShouldStop &));
  template<class ActionT>
  void finish(
    const GoalHandle<ActionT> & goal, const Outcome & outcome, const std::stop_token & stop);

  [[nodiscard]] bool isValid(const MoveToNamedPose::Goal & goal) const;
  [[nodiscard]] bool isValid(const PickAction::Goal & goal) const;
  [[nodiscard]] bool isValid(const PlaceAction::Goal & goal) const;
  [[nodiscard]] bool isValid(const HandoverAction::Goal & goal) const;
  [[nodiscard]] Outcome moveToNamedPose(
    const GoalHandle<MoveToNamedPose> & goal, const ShouldStop & shouldStop);
  /// Takes both arms and the torso to a pose with an object in a hand. MoveIt could
  /// tilt the hand on the way, and the object turns in it. Straight from one pose to
  /// another the hand stays level, but the way has to be free. If the torso has to go
  /// far up, the arms move meanwhile.
  [[nodiscard]] Outcome carryTo(
    const std::string & pose, const JointTarget & target, const ShouldStop & shouldStop);
  /// The same with a bag that hangs from `side`: that arm stays as it is, so the bag
  /// does not swing.
  [[nodiscard]] Outcome moveAround(
    Side side, const std::string & pose, const JointTarget & target,
    const ShouldStop & shouldStop);
  [[nodiscard]] Outcome pick(const GoalHandle<PickAction> & goal, const ShouldStop & shouldStop);
  [[nodiscard]] Outcome place(const GoalHandle<PlaceAction> & goal, const ShouldStop & shouldStop);

  [[nodiscard]] Outcome handover(
    const GoalHandle<HandoverAction> & goal, const ShouldStop & shouldStop);

  /// Throws std::invalid_argument if a parameter makes no sense.
  [[nodiscard]] ManipulationConfig readConfig() const;

  /// std::nullopt if the robot does not know where it is.
  [[nodiscard]] std::optional<Box> toBase(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Vector3 & size) const;
  [[nodiscard]] std::optional<RobotPosture> readPosture() const;

  /// After a cancellation the arms still take a moment to stop, and MoveIt rejects a
  /// plan that does not begin where they are.
  void waitUntilStill(const ShouldStop & shouldStop) const;
  void checkGrippers();
  void publishStatus();
  void stopWorker();
  void release();

  bool m_isActive{false};
  std::atomic<bool> m_isBusy{false};
  ArmAllocator m_allocator;  // it outlives a cleanup: the grippers do not open
  std::optional<NamedPoses> m_poses;
  ManipulationConfig m_config;
  std::unique_ptr<JointReader> m_joints;
  std::unique_ptr<tf2_ros::Buffer> m_tfBuffer;
  std::unique_ptr<tf2_ros::TransformListener> m_tfListener;
  std::unique_ptr<ArmController> m_arms;
  std::unique_ptr<GripperController> m_grippers;
  std::unique_ptr<SceneEditor> m_scene;
  std::unique_ptr<Pick> m_pick;
  std::unique_ptr<Place> m_place;
  std::unique_ptr<Handover> m_handover;
  rclcpp::Publisher<Status>::SharedPtr m_statusPublisher;
  rclcpp::TimerBase::SharedPtr m_statusTimer;
  rclcpp_action::Server<MoveToNamedPose>::SharedPtr m_moveServer;
  rclcpp_action::Server<PickAction>::SharedPtr m_pickServer;
  rclcpp_action::Server<PlaceAction>::SharedPtr m_placeServer;
  rclcpp_action::Server<HandoverAction>::SharedPtr m_handoverServer;
  std::jthread m_worker;  // last: it uses all of the above
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__MANIPULATION_SERVER_HPP_
