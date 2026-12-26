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

#ifndef JUSTINA_MANIPULATION__PICK_HPP_
#define JUSTINA_MANIPULATION__PICK_HPP_

#include <Eigen/Geometry>

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/arm_allocator.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/grasp_planner.hpp"
#include "justina_manipulation/gripper_controller.hpp"
#include "justina_manipulation/scene_editor.hpp"

namespace justina_manipulation
{

/// What Pick needs to know about the robot when it starts.
struct RobotPosture
{
  double torso;                             // m
  std::map<Side, Eigen::Vector3d> shoulders;  // in kBaseFrame
};

/// Takes an object from a surface: opens the gripper, goes in front of the
/// object, advances in a straight line, closes, lifts and folds the arm.
class Pick
{
public:
  using Outcome = justina_interfaces::msg::ManipulationOutcome;

  /// The controllers and the scene belong to the caller and outlive it.
  Pick(
    ArmController & arms, GripperController & grippers, SceneEditor & scene,
    NamedPoses poses);

  /// Called when a step begins: approach, grasp, lift or retreat.
  using OnStep = std::function<void(const std::string &)>;

  /// Called at the end if the gripper has the object, whether or not the arm
  /// could fold, with the angle of the fingers.
  using OnHeld = std::function<void(Side, double)>;

  /// Tries the arms in order and blocks until it ends. The object is in
  /// kBaseFrame. The arm goes close to the body; if it cannot, the outcome is
  /// PLAN_FAILED with the first arm that it tried, and nothing moved. With
  /// mayOpenArm it opens to the side instead, where MoveIt only knows what the
  /// camera saw.
  [[nodiscard]] Outcome run(
    const Box & object, const std::vector<Side> & sides, const RobotPosture & posture,
    bool mayOpenArm, const OnStep & onStep, const OnHeld & onHeld,
    const ShouldStop & shouldStop);

private:
  /// The poses between the folded arm and the front of the object, and whether
  /// the arm moves straight from one to the next.
  struct Route
  {
    std::vector<std::string> poses;
    bool isDirect;
  };

  static const Route kCloseRoute;
  static const Route kOpenRoute;

  struct Candidate
  {
    Side side;
    double torso;
    Grasp grasp;
  };

  /// A grasp that the arm can do from beginning to end.
  struct Plan
  {
    Box object;
    Side side;
    double torso;
    double torsoToCarry;
    bool hasToMoveTorso;
    Grasp grasp;
    moveit_msgs::msg::RobotTrajectory back;  // from the grasp to the front of the object
    Route route;
  };

  /// The grasps that have a chance, best first.
  [[nodiscard]] static std::vector<Candidate> listCandidates(
    const Box & object, const std::vector<Side> & sides, const RobotPosture & posture);
  /// Puts the object in the scene and looks for the straight line that ends in the
  /// grasp. The answer goes backwards, from the grasp to the front of the object,
  /// so the arm that does it in reverse ends exactly there.
  [[nodiscard]] std::optional<moveit_msgs::msg::RobotTrajectory> findLine(
    const Route & route, const Box & object, const Candidate & candidate);
  /// Whether nothing is in the way of the poses of a route.
  [[nodiscard]] bool isFree(const Route & route, Side side, double torso);
  /// The same from the last of them to the front of the object, with the gripper
  /// open.
  [[nodiscard]] bool canGoInFront(
    const Route & route, const Candidate & candidate, const JointPositions & before);
  [[nodiscard]] Outcome grasp(
    const Plan & plan, const OnStep & onStep, const OnHeld & onHeld,
    const ShouldStop & shouldStop);
  /// From the folded arm to where the straight line begins, with the gripper open.
  [[nodiscard]] Outcome goInFront(const Plan & plan, const ShouldStop & shouldStop);
  /// Lifts what the gripper holds, also with the torso, and brings it back.
  [[nodiscard]] Outcome carry(
    const Plan & plan, const OnStep & onStep, const ShouldStop & shouldStop);
  /// Whether the object is still between the fingers, as far as the gripper tells.
  [[nodiscard]] bool checkGrasp(Side side, const ShouldStop & shouldStop);
  /// Brings the object close to the body, always with the same two motions: over
  /// the edge of the table and then back. If something is in the way of one of
  /// them, MoveIt looks for another way to the same place.
  [[nodiscard]] Outcome bringBack(Side side, const ShouldStop & shouldStop);
  /// Folds the empty arm the way it came. If it cannot, MoveIt looks for another
  /// way, also through the raised pose.
  [[nodiscard]] Outcome fold(Side side, const ShouldStop & shouldStop);
  [[nodiscard]] Outcome moveTorso(double height, const ShouldStop & shouldStop);
  [[nodiscard]] Outcome moveToPose(
    Side side, const std::string & pose, const ShouldStop & shouldStop);
  /// After a failure: opens the gripper and leaves, back and up.
  void goBack(const Plan & plan, const ShouldStop & shouldStop);
  /// It does not look for collisions.
  [[nodiscard]] Outcome moveLine(
    Side side, const Eigen::Isometry3d & end, const ShouldStop & shouldStop);

  ArmController & m_arms;
  GripperController & m_grippers;
  SceneEditor & m_scene;
  NamedPoses m_poses;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__PICK_HPP_
