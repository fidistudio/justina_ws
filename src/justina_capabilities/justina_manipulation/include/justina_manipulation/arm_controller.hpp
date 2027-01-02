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

#include <Eigen/Geometry>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/calls.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/srv/get_cartesian_path.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace justina_manipulation
{

struct ArmConfig
{
  double planningTime{0.0};     // s that the planner may take
  double velocityScaling{0.0};  // (0, 1], of the limits of justina_moveit_config
  std::chrono::duration<double> motionTimeout{0.0};  // planning and moving, all together
};

[[nodiscard]] justina_interfaces::msg::ManipulationOutcome makeOutcome(
  std::uint8_t code, const std::string & message = "");

/// The code of ManipulationOutcome for an error of MoveIt.
[[nodiscard]] justina_interfaces::msg::ManipulationOutcome toOutcome(
  const moveit_msgs::msg::MoveItErrorCodes & error);

/// Moves the arms and the torso with MoveIt: move_group plans a motion without
/// collisions and executes it on the trajectory controllers. Poses are those
/// of the grasping frame of an arm, in kBaseFrame.
///
/// It talks to the actions and services of move_group and not through
/// MoveGroupInterface, which only accepts an rclcpp::Node and this is a
/// lifecycle node.
class ArmController
{
public:
  ArmController(rclcpp_lifecycle::LifecycleNode & node, ArmConfig config);

  /// Whether move_group answers before the timeout.
  [[nodiscard]] bool waitForMoveIt(std::chrono::duration<double> timeout) const;

  /// Plans a motion around what is in the way, and moves. The speed is a
  /// fraction of the usual one, and of the acceleration too.
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome moveTo(
    const JointTarget & target, const ShouldStop & shouldStop, double speed = 1.0);

  /// Moves every joint straight to its target, all at once: from the same place
  /// it is always the same motion. It does not go around what is in the way, it
  /// fails without moving.
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome moveDirectly(
    const JointTarget & target, const ShouldStop & shouldStop, double speed = 1.0);

  /// Takes the torso to its place in `target` and meanwhile the arms, straight from
  /// `start`, where they are now. They end with the torso, so it has to have a long way
  /// to go, and never be there already. If it goes up, the arms wait until it is at
  /// `armsFrom` (m). If something is in the way it fails without moving.
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome moveWithTorso(
    const JointPositions & start, const JointTarget & target, const ShouldStop & shouldStop,
    double armsFrom = 0.0);

  /// Whether nothing is in the way of moveWithTorso. Nothing moves.
  [[nodiscard]] bool canMoveWithTorso(const JointPositions & start, const JointTarget & target);

  /// Whether there is a way with the robot at `start` (joints that it does not
  /// name are where they are now): the direct one, or any. Nothing moves.
  [[nodiscard]] bool canMove(
    const JointPositions & start, const JointTarget & target, bool isDirect);

  /// The joints that take an arm to a pose without collisions, or std::nullopt.
  /// The search begins at `seed`; the joints that it does not have are where
  /// they are now.
  [[nodiscard]] std::optional<JointPositions> solveIk(
    Side side, const Eigen::Isometry3d & pose, const JointPositions & seed,
    bool avoidCollisions = true);

  /// A straight motion of an arm that begins with the robot at `start` (joints
  /// that it does not name are where they are now), or std::nullopt if the arm
  /// cannot do all of it. Without collisions only if it is asked to.
  [[nodiscard]] std::optional<moveit_msgs::msg::RobotTrajectory> planLine(
    Side side, const JointPositions & start, const Eigen::Isometry3d & end,
    bool avoidCollisions);

  /// Where the hand is with those joints, or std::nullopt if MoveIt does not answer.
  [[nodiscard]] std::optional<Eigen::Isometry3d> handAt(Side side, const JointPositions & joints);

  /// The torso from `start` to another height and meanwhile an arm, with the hand in a
  /// straight line to `end`: joint by joint it goes some cm up and down. std::nullopt if the
  /// arm cannot do it or something is in the way. The torso has to move.
  [[nodiscard]] std::optional<moveit_msgs::msg::RobotTrajectory> planLineWithTorso(
    Side side, const JointPositions & start, const Eigen::Isometry3d & end, double torso);

  /// Moves along a planned trajectory.
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome execute(
    const moveit_msgs::msg::RobotTrajectory & trajectory, const ShouldStop & shouldStop);

private:
  using MoveGroup = moveit_msgs::action::MoveGroup;
  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
  using GetPositionFK = moveit_msgs::srv::GetPositionFK;
  using GetPositionIK = moveit_msgs::srv::GetPositionIK;
  using GetCartesianPath = moveit_msgs::srv::GetCartesianPath;
  using GetStateValidity = moveit_msgs::srv::GetStateValidity;

  [[nodiscard]] MoveGroup::Goal makeGoal(const JointTarget & target, double speed) const;
  [[nodiscard]] MoveGroup::Goal makeDirectGoal(const JointTarget & target, double speed) const;
  [[nodiscard]] justina_interfaces::msg::ManipulationOutcome move(
    const MoveGroup::Goal & goal, const ShouldStop & shouldStop);
  /// The same as solveIk, next to `seed`, which has every joint of the arm. It may touch
  /// something.
  [[nodiscard]] std::optional<JointPositions> solveIkNear(
    Side side, const Eigen::Isometry3d & pose, const JointPositions & seed);
  /// What would touch with those joints there, or std::nullopt if nothing does.
  [[nodiscard]] std::optional<std::string> findContact(const JointTarget & target);
  /// The first one along a trajectory.
  [[nodiscard]] std::optional<std::string> findContact(
    const std::string & group, const moveit_msgs::msg::RobotTrajectory & trajectory);

  ArmConfig m_config;
  rclcpp::Clock::SharedPtr m_clock;  // that of the simulation in Gazebo
  // Not the default group of the node: a callback there may wait for a motion.
  rclcpp::CallbackGroup::SharedPtr m_callbackGroup;
  rclcpp_action::Client<MoveGroup>::SharedPtr m_moveGroup;
  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr m_execute;
  rclcpp::Client<GetPositionFK>::SharedPtr m_fk;
  rclcpp::Client<GetPositionIK>::SharedPtr m_ik;
  rclcpp::Client<GetCartesianPath>::SharedPtr m_linePlanner;
  rclcpp::Client<GetStateValidity>::SharedPtr m_validity;
};

/// The same motion from its end to its beginning.
[[nodiscard]] moveit_msgs::msg::RobotTrajectory reversed(
  moveit_msgs::msg::RobotTrajectory trajectory);

/// A motion of the torso with the rest of the joints of `end`, which go straight from
/// `start`, all at the same fraction of their way: so what is level stays level. Going
/// up, they wait until the torso is at `armsFrom` (m).
[[nodiscard]] moveit_msgs::msg::RobotTrajectory alongTorso(
  const moveit_msgs::msg::RobotTrajectory & torso, const JointPositions & start,
  const JointPositions & end, double armsFrom);

/// The joints at the end of a trajectory.
[[nodiscard]] JointPositions lastPoint(const moveit_msgs::msg::RobotTrajectory & trajectory);

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__ARM_CONTROLLER_HPP_
