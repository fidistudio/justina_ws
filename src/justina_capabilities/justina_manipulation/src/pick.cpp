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

#include "justina_manipulation/pick.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <tuple>
#include <utility>

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;

constexpr auto kFoldedPose = "navigate";
constexpr auto kRaisedPose = "raised";
constexpr auto kCarryPose = "carry";
constexpr auto kTorsoJoint = "torso_joint";
constexpr double kApproach{0.07};         // m of the straight line to the object
constexpr double kLift{0.05};             // m straight up
constexpr double kSameHeight{0.01};       // m; the torso does not move for less
constexpr double kWristToGrasp{0.23};     // m from arm_<side>_6_link to the grasping frame
constexpr double kShoulderToWrist{0.42};  // m with the arm stretched
constexpr int kMaxTries{3};
constexpr double kCarrySpeed{0.4};        // of the full speed, so the object does not slip
constexpr double kMinClosing{0.05};       // rad that the fingers close, at least, if they work
constexpr std::array kTorsoHeights{0.0, 0.1, 0.2, 0.3};
constexpr double kShoulderAbove{0.25};    // m over the object: there the arm folds best
constexpr double kWorthMoving{0.05};      // m; the torso is slow
constexpr double kTorsoLift{0.10};        // m that the torso adds to kLift
constexpr double kLowestCarry{0.15};      // m of the torso, for the pose carry

[[nodiscard]] Eigen::Isometry3d movedBy(Eigen::Isometry3d pose, const Eigen::Vector3d & motion)
{
  pose.pretranslate(motion);
  return pose;
}

/// Quick check, to ask MoveIt only about the grasps that have a chance.
[[nodiscard]] bool isInReach(const Grasp & grasp, const Eigen::Vector3d & shoulder)
{
  const Eigen::Vector3d wrist = grasp.frame.translation() - kWristToGrasp * grasp.approach;
  return (wrist - shoulder).norm() < kShoulderToWrist;
}

/// First the closest to the best one. Where the torso is now has some advantage.
[[nodiscard]] std::vector<double> torsoHeights(double now, double best)
{
  std::vector<double> heights{now};
  std::ranges::copy_if(
    kTorsoHeights, std::back_inserter(heights),
    [now](double height) {return std::abs(height - now) > kSameHeight;});
  std::ranges::sort(
    heights, {}, [now, best](double height) {
      return std::abs(height - best) - (height == now ? kWorthMoving : 0.0);
    });
  return heights;
}

[[nodiscard]] bool isDone(const ManipulationOutcome & outcome)
{
  return outcome.code == ManipulationOutcome::SUCCEEDED;
}

}  // namespace

Pick::Pick(
  ArmController & arms, GripperController & grippers, SceneEditor & scene, NamedPoses poses)
: m_arms{arms}, m_grippers{grippers}, m_scene{scene}, m_poses{std::move(poses)}
{
}

ManipulationOutcome Pick::run(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture,
  const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop)
{
  if (sides.empty()) {
    return makeOutcome(ManipulationOutcome::ARM_BUSY, "the arm already holds something");
  }
  onStep("approach");
  auto outcome = makeOutcome(
    ManipulationOutcome::NO_IK, "no free arm can hold the object from where the robot is");
  double torso = posture.torso;
  int tries = 0;
  for (const Candidate & candidate : listCandidates(object, sides, posture)) {
    if (shouldStop()) {
      outcome = makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
      break;
    }
    const auto before = findStart(object, candidate);
    if (!before) {
      continue;
    }
    const Plan plan{
      object, candidate.side, candidate.torso,
      std::abs(candidate.torso - torso) > kSameHeight, candidate.grasp, *before};
    bool isHeld = false;
    outcome = grasp(
      plan, onStep, [&](Side side, double angle) {
        isHeld = true;
        onHeld(side, angle);
      }, shouldStop);
    outcome.arm_used = toString(plan.side) + "_arm";
    // MoveIt may not find the way to a grasp that looked good: try another one.
    const bool isWayBlocked = outcome.code == ManipulationOutcome::PLAN_FAILED ||
      outcome.code == ManipulationOutcome::COLLISION;
    if (isHeld || !isWayBlocked || ++tries == kMaxTries) {
      break;
    }
    torso = candidate.torso;
  }
  m_scene.removeSurface();
  return outcome;
}

std::vector<Pick::Candidate> Pick::listCandidates(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture)
{
  std::vector<Candidate> candidates;
  for (const Side side : sides) {
    const double best = posture.torso + object.pose.translation().z() + kShoulderAbove -
      posture.shoulders.at(side).z();
    for (const double torso : torsoHeights(posture.torso, best)) {
      Eigen::Vector3d shoulder = posture.shoulders.at(side);
      shoulder.z() += torso - posture.torso;
      for (const Grasp & grasp : planGrasps(object, shoulder)) {
        if (isInReach(grasp, shoulder)) {
          candidates.push_back({side, torso, grasp});
        }
      }
    }
  }
  return candidates;
}

std::optional<JointPositions> Pick::findStart(const Box & object, const Candidate & candidate)
{
  const auto & [side, torso, grasp] = candidate;
  if (!m_scene.add(side, object) || !m_scene.allowContact(side, true)) {
    return std::nullopt;
  }
  const auto before = findLine(side, grasp, torso);
  if (!before) {
    m_scene.remove(side);
  }
  return before;
}

std::optional<JointPositions> Pick::findLine(Side side, const Grasp & grasp, double torso)
{
  // The search begins at the raised arm, to find a grasp close to it.
  auto seed = m_poses.find(kRaisedPose, side).value().positions;
  seed[kTorsoJoint] = torso;
  auto joints = m_arms.solveIk(side, grasp.frame, seed);
  if (!joints) {
    return std::nullopt;
  }
  // From the grasp backwards, so the arm that advances ends exactly there.
  (*joints)[kTorsoJoint] = torso;
  const auto lift = m_arms.planLine(
    side, *joints, movedBy(grasp.frame, kLift * Eigen::Vector3d::UnitZ()), false);
  if (!lift) {
    return std::nullopt;
  }
  const auto back = m_arms.planLine(
    side, *joints, movedBy(grasp.frame, -kApproach * grasp.approach), true);
  return back ? std::optional{lastPoint(*back)} : std::nullopt;
}

ManipulationOutcome Pick::grasp(
  const Plan & plan, const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop)
{
  auto outcome = goInFront(plan, shouldStop);
  const bool isInFront = isDone(outcome);
  if (isInFront) {
    outcome = moveLine(plan.side, plan.grasp.frame, shouldStop);
  }
  if (isDone(outcome)) {
    onStep("grasp");
    const auto angle = m_grippers.close(plan.side, shouldStop);
    if (shouldStop()) {
      // Nobody would know what is in the gripper.
      std::ignore = m_grippers.open(plan.side, plan.grasp.opening, neverStop);
      outcome = makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
    } else if (!angle || *angle > plan.grasp.opening - kMinClosing) {
      outcome = makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not close");
    } else if (*angle < kClosedAngle) {
      outcome = makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper closed on nothing");
    } else {
      outcome = carry(plan, onStep, shouldStop);
      if (outcome.code == ManipulationOutcome::GRASP_FAILED) {
        m_scene.remove(plan.side);
      } else {
        onHeld(plan.side, *angle);
      }
      return outcome;
    }
  }
  // After a cancellation the arm stays where it is.
  if (outcome.code != ManipulationOutcome::PREEMPTED) {
    if (isInFront) {
      goBack(plan, shouldStop);
    }
    std::ignore = fold(plan.side, kFoldedPose, shouldStop);
  }
  m_scene.remove(plan.side);
  return outcome;
}

ManipulationOutcome Pick::goInFront(const Plan & plan, const ShouldStop & shouldStop)
{
  // Until the last centimetres the gripper avoids the object as anything else.
  std::ignore = m_scene.allowContact(plan.side, false);
  // The torso first, with the arm folded: it is slow and both arms share it.
  if (plan.hasToMoveTorso) {
    if (const auto outcome = moveTorso(plan.torso, shouldStop); !isDone(outcome)) {
      return outcome;
    }
  }
  if (!m_grippers.open(plan.side, plan.grasp.opening, shouldStop)) {
    return shouldStop() ?
           makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
           makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
  }
  if (const auto outcome = moveToPose(plan.side, kRaisedPose, shouldStop); !isDone(outcome)) {
    return outcome;
  }
  const JointTarget before{
    .group = "arm_" + toString(plan.side), .positions = plan.before};
  const auto outcome = m_arms.moveTo(before, shouldStop);
  std::ignore = m_scene.allowContact(plan.side, true);
  return outcome;
}

ManipulationOutcome Pick::carry(
  const Plan & plan, const OnStep & onStep, const ShouldStop & shouldStop)
{
  onStep("lift");
  std::ignore = m_scene.attach(plan.side, plan.object);
  // First with the arm, which is fast, and then with the torso, which gives the
  // arm room to fold. If one of them cannot, the other may be enough.
  const auto lifted = movedBy(plan.grasp.frame, kLift * Eigen::Vector3d::UnitZ());
  auto outcome = moveLine(plan.side, lifted, shouldStop);
  if (outcome.code != ManipulationOutcome::PREEMPTED) {
    outcome = moveTorso(
      std::clamp(plan.torso + kTorsoLift, kLowestCarry, kTorsoHeights.back()), shouldStop);
  }
  std::ignore = m_scene.allowContact(plan.side, false);
  if (outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  // The camera does not see behind the hand, where the object was, and there it
  // would still be an obstacle.
  m_scene.lookAgain(plan.object);
  const bool isLifted = checkGrasp(plan.side, shouldStop);
  onStep("retreat");
  if (!isLifted) {
    m_scene.remove(plan.side);
  }
  outcome = isLifted ?
    fold(plan.side, kCarryPose, shouldStop, kCarrySpeed) :
    fold(plan.side, kFoldedPose, shouldStop);
  if (outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  if (!isLifted || !checkGrasp(plan.side, shouldStop)) {
    return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the object slipped off the gripper");
  }
  if (!isDone(outcome)) {
    outcome.message = "it holds the object, but the arm cannot fold: " + outcome.message;
  }
  return outcome;
}

bool Pick::checkGrasp(Side side, const ShouldStop & shouldStop)
{
  // Closing again does not move the fingers unless the object is gone.
  const auto angle = m_grippers.close(side, shouldStop);
  return !angle || *angle > kClosedAngle;
}

void Pick::goBack(const Plan & plan, const ShouldStop & shouldStop)
{
  std::ignore = m_grippers.open(plan.side, plan.grasp.opening, shouldStop);
  const Eigen::Vector3d away =
    kLift * Eigen::Vector3d::UnitZ() - kApproach * plan.grasp.approach;
  std::ignore = moveLine(plan.side, movedBy(plan.grasp.frame, away), shouldStop);
  std::ignore = m_scene.allowContact(plan.side, false);
  m_scene.lookAgain(plan.object);
}

ManipulationOutcome Pick::fold(
  Side side, const std::string & pose, const ShouldStop & shouldStop, double speed)
{
  auto outcome = moveToPose(side, pose, shouldStop, speed);
  if (isDone(outcome) || outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  outcome = moveToPose(side, kRaisedPose, shouldStop, speed);
  return isDone(outcome) ? moveToPose(side, pose, shouldStop, speed) : outcome;
}

ManipulationOutcome Pick::moveTorso(double height, const ShouldStop & shouldStop)
{
  return m_arms.moveTo({.group = "torso", .positions = {{kTorsoJoint, height}}}, shouldStop);
}

ManipulationOutcome Pick::moveToPose(
  Side side, const std::string & pose, const ShouldStop & shouldStop, double speed)
{
  return m_arms.moveTo(m_poses.find(pose, side).value(), shouldStop, speed);
}

ManipulationOutcome Pick::moveLine(
  Side side, const Eigen::Isometry3d & end, const ShouldStop & shouldStop)
{
  const auto line = m_arms.planLine(side, {}, end, false);
  return line ?
         m_arms.execute(*line, shouldStop) :
         makeOutcome(ManipulationOutcome::PLAN_FAILED, "the arm cannot move in a straight line");
}

}  // namespace justina_manipulation
