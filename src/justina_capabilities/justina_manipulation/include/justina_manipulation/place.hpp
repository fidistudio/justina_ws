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

#ifndef JUSTINA_MANIPULATION__PLACE_HPP_
#define JUSTINA_MANIPULATION__PLACE_HPP_

#include <Eigen/Geometry>

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/arm_allocator.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/arm_motions.hpp"
#include "justina_manipulation/grasp_planner.hpp"
#include "justina_manipulation/gripper_controller.hpp"
#include "justina_manipulation/manipulation_config.hpp"
#include "justina_manipulation/scene_editor.hpp"

namespace justina_manipulation
{

/// Leaves upright on a surface what a gripper holds, with the way back of Pick in
/// reverse: over the edge of the table and above the place, with the torso going down on
/// the way, because on a shelf there is another one above. Then the torso goes down the
/// rest, which is a vertical line, the gripper opens and the arm leaves.
class Place
{
public:
  using Outcome = justina_interfaces::msg::ManipulationOutcome;

  /// The controllers and the scene belong to the caller and outlive it.
  Place(
    ArmController & arms, GripperController & grippers, SceneEditor & scene,
    NamedPoses poses, ManipulationConfig config);

  /// Called when a step begins: approach, lower, release or retreat.
  using OnStep = std::function<void(const std::string &)>;

  /// Called when the gripper is about to let the object go.
  using OnReleased = std::function<void()>;

  /// Goes to the first of the places that the arm reaches with nothing in the way,
  /// and blocks until it ends. They are where the base of the object goes, in
  /// kBaseFrame. If there is none, nothing moves.
  [[nodiscard]] Outcome run(
    const HeldObject & object, Side side, const std::vector<Eigen::Vector3d> & spots,
    const RobotPosture & posture, const OnStep & onStep, const OnReleased & onReleased,
    const ShouldStop & shouldStop);

private:
  /// A way to leave the object that the arm can do from beginning to end.
  struct Plan
  {
    double torso;           // m, to leave it
    JointPositions edge{};  // of the arm and the torso, for the object to pass over the edge
    JointPositions above;   // the same, just over the place
    JointPositions behind;  // the same, once the empty hand is out of the object
    moveit_msgs::msg::RobotTrajectory back;  // of the empty hand
    // From the edge to the place, and the empty hand to the edge, in a straight line: only if
    // joint by joint something is in the way.
    std::optional<moveit_msgs::msg::RobotTrajectory> lineIn{};
    std::optional<moveit_msgs::msg::RobotTrajectory> lineOut{};
  };

  [[nodiscard]] std::optional<Plan> findPlan(
    const HeldObject & object, Side side, const Eigen::Vector3d & spot,
    const RobotPosture & posture, const ShouldStop & shouldStop, Outcome & outcome);
  /// The whole way of one placement, also of the way back, or std::nullopt;
  /// outcome says if it was because something is in the way.
  [[nodiscard]] std::optional<Plan> check(
    const Grasp & placement, Side side, double torso, double torsoAbove, Outcome & outcome);
  /// The same for something tall on a shelf, which only fits if the hand goes straight.
  [[nodiscard]] std::optional<Plan> checkLine(
    const Grasp & placement, Side side, double torso, double torsoAbove);
  /// The plan from just over the place on, with the arm at `joints`; the edge is missing.
  [[nodiscard]] std::optional<Plan> planOver(
    const Grasp & placement, Side side, double torso, JointPositions joints, double torsoOver);
  /// Whether nothing is in the way of a plan, apart from what goes between the edge and the
  /// place.
  [[nodiscard]] bool isFree(const Plan & plan, Side side);
  /// To the surface, with the object still in the gripper.
  [[nodiscard]] Outcome lower(
    const Plan & plan, Side side, const OnStep & onStep, const ShouldStop & shouldStop);
  /// Between the edge and the place, the torso too if it is not at the same height.
  [[nodiscard]] Outcome reach(
    const JointPositions & start, const JointPositions & end, Side side,
    const ShouldStop & shouldStop, double speed);
  /// Whether nothing is in the way of reach.
  [[nodiscard]] bool canReach(
    const JointPositions & start, const JointPositions & end, Side side);
  /// The empty hand backwards, the torso up and the arm against the body, folded if
  /// there is room.
  /// If something is in the way it stops there: the other ways open the arm to
  /// the side, where the camera is not looking.
  [[nodiscard]] Outcome retreat(const Plan & plan, Side side, const ShouldStop & shouldStop);

  ArmController & m_arms;
  GripperController & m_grippers;
  SceneEditor & m_scene;
  ManipulationConfig m_config;
  // The close route of Pick, so the arm never opens to the side.
  Route m_toSurface;
  ArmMotions m_motions;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__PLACE_HPP_
