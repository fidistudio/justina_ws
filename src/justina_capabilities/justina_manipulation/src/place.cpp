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

#include "justina_manipulation/place.hpp"

#include <algorithm>
#include <tuple>
#include <utility>

#include "rclcpp/logging.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;

// Between the body and the surface, as in Pick. Always straight from one pose to
// the next, so the arm never opens to the side.
const Route kToSurface{.poses = {kCarryPose, kEdgePose}, .isDirect = true};
const Route kToBody{.poses = {kEdgePose, kCarryPose}, .isDirect = true};
const Route kOverEdge{.poses = {kEdgePose}, .isDirect = true};
const Route kToFold{.poses = {kFoldedPose}, .isDirect = true};

}  // namespace

Place::Place(
  ArmController & arms, GripperController & grippers, SceneEditor & scene, NamedPoses poses)
: m_arms{arms}, m_grippers{grippers}, m_scene{scene}, m_motions{arms, std::move(poses)}
{
}

ManipulationOutcome Place::run(
  const HeldObject & object, Side side, const std::vector<Eigen::Vector3d> & spots,
  const RobotPosture & posture, const OnStep & onStep, const OnReleased & onReleased,
  const ShouldStop & shouldStop)
{
  onStep("approach");
  auto outcome = makeOutcome(
    ManipulationOutcome::NO_IK, "the arm does not reach any of the places from where the robot is");
  std::optional<Plan> plan;
  for (const auto & spot : spots) {
    plan = findPlan(object, side, spot, posture, shouldStop, outcome);
    if (plan || shouldStop()) {
      break;
    }
  }
  std::ignore = m_scene.allowContact(side, false);
  if (shouldStop()) {
    return makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
  }
  if (!plan) {
    return outcome;
  }
  RCLCPP_INFO(
    rclcpp::get_logger("place"), "%s arm, torso at %.2f m and then down to %.2f m",
    toString(side).c_str(), plan->torsoAbove, plan->torso);

  outcome = lower(*plan, side, onStep, shouldStop);
  if (!isDone(outcome)) {
    if (outcome.code != ManipulationOutcome::PREEMPTED) {
      std::ignore = m_scene.allowContact(side, false);
      // With the torso down the arm would meet the edge of the table.
      if (isDone(m_motions.moveTorso(plan->torsoAbove, shouldStop))) {
        std::ignore = m_motions.goAlong(kToBody, side, shouldStop, kCarrySpeed);
      }
    }
    return outcome;
  }

  onStep("release");
  // Closing again does not move the fingers unless the object is gone.
  const auto angle = m_grippers.close(side, shouldStop);
  const bool isGone = angle && *angle < kClosedAngle;
  onReleased();
  if (!m_grippers.open(side, object.opening, shouldStop)) {
    return shouldStop() ?
           makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
           makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
  }
  m_scene.remove(side);

  onStep("retreat");
  outcome = retreat(*plan, side, shouldStop);
  if (isGone) {
    return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the object slipped off the gripper");
  }
  if (!isDone(outcome) && outcome.code != ManipulationOutcome::PREEMPTED) {
    outcome = makeOutcome(
      ManipulationOutcome::NOT_FOLDED,
      "it left the object, but the arm cannot fold: " + outcome.message);
  }
  return outcome;
}

std::optional<Place::Plan> Place::findPlan(
  const HeldObject & object, Side side, const Eigen::Vector3d & spot,
  const RobotPosture & posture, const ShouldStop & shouldStop, Outcome & outcome)
{
  for (const double torso : torsoHeights(posture, spot.z() + 0.5 * object.box.size.z())) {
    const double torsoAbove = std::max(torso + kLift, torsoToCarry(posture, spot.z()));
    if (torsoAbove > kHighestTorso + kSameHeight) {
      continue;
    }
    Eigen::Vector3d shoulder = posture.shoulders.at(side);
    shoulder.z() += torso - posture.torso;
    for (const Grasp & placement : planPlacements(object.box, object.opening, spot, shoulder)) {
      if (shouldStop()) {
        return std::nullopt;
      }
      if (!isInReach(placement, shoulder)) {
        continue;
      }
      if (const auto plan = check(placement, side, torso, torsoAbove, outcome)) {
        return plan;
      }
    }
  }
  return std::nullopt;
}

std::optional<Place::Plan> Place::check(
  const Grasp & placement, Side side, double torso, double torsoAbove, Outcome & outcome)
{
  // On the surface, the object touches it.
  std::ignore = m_scene.allowContact(side, true);
  const auto joints =
    m_arms.solveIk(side, placement.frame, m_motions.jointsAt(kEdgePose, side, torso));
  if (!joints) {
    return std::nullopt;
  }
  auto onSurface = *joints;
  onSurface[kTorsoJoint] = torso;
  const auto back = m_arms.planLine(
    side, onSurface, movedBy(placement.frame, -kApproach * placement.approach), true);
  if (!back) {
    return std::nullopt;
  }
  auto above = *joints;
  above[kTorsoJoint] = torsoAbove;
  const JointTarget down{.group = "torso", .positions = {{kTorsoJoint, torso}}};
  // The way back too, before moving anything: with the object still in the hand
  // there is even less room.
  auto behind = lastPoint(*back);
  behind[fingerJoint(side)] = placement.opening;
  behind[kTorsoJoint] = torso;
  const JointTarget up{.group = "torso", .positions = {{kTorsoJoint, torsoAbove}}};
  bool isFree = m_arms.canMove(above, down, false) && m_arms.canMove(behind, up, false);
  std::ignore = m_scene.allowContact(side, false);
  auto overEdge = m_motions.jointsAt(kEdgePose, side, torsoAbove);
  isFree = isFree && m_motions.isFree(
    m_motions.jointsAt(kCarryPose, side, torsoAbove), kOverEdge, side, torsoAbove) &&
    m_arms.canMove(overEdge, targetOf(side, *joints), true);
  overEdge[fingerJoint(side)] = placement.opening;
  isFree = isFree && m_arms.canMove(overEdge, targetOf(side, lastPoint(*back)), true);
  if (!isFree) {
    outcome = makeOutcome(
      ManipulationOutcome::PLAN_FAILED, "something is in the way of every place");
    return std::nullopt;
  }
  return Plan{torsoAbove, torso, *joints, *back};
}

ManipulationOutcome Place::lower(
  const Plan & plan, Side side, const OnStep & onStep, const ShouldStop & shouldStop)
{
  // The torso first: with it down, the arm touches the base in carry.
  auto outcome = m_motions.moveTorso(plan.torsoAbove, shouldStop);
  if (isDone(outcome)) {
    outcome = m_motions.goAlong(kToSurface, side, shouldStop, kCarrySpeed);
  }
  if (isDone(outcome)) {
    outcome = m_arms.moveDirectly(targetOf(side, plan.joints), shouldStop, kCarrySpeed);
  }
  if (isDone(outcome)) {
    onStep("lower");
    std::ignore = m_scene.allowContact(side, true);
    outcome = m_motions.moveTorso(plan.torso, shouldStop);
  }
  return outcome;
}

ManipulationOutcome Place::retreat(
  const Plan & plan, Side side, const ShouldStop & shouldStop)
{
  auto outcome = m_arms.execute(plan.back, shouldStop);
  if (isDone(outcome)) {
    // With the torso down the arm would meet the edge of the table.
    outcome = m_motions.moveTorso(plan.torsoAbove, shouldStop);
  }
  if (isDone(outcome)) {
    outcome = m_motions.goAlong(kToBody, side, shouldStop);
  }
  if (isDone(outcome)) {
    m_grippers.rest(side);
    // Not as close to the body as carry: if the table does not let it, it stays.
    std::ignore = m_motions.goAlong(kToFold, side, shouldStop);
  }
  return shouldStop() ? makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") : outcome;
}

}  // namespace justina_manipulation
