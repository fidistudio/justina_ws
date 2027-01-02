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

// m; for less, the torso only goes down once the hand is over the place.
constexpr double kDownOnTheWay{0.07};
// m lower than usual over the edge, for a tall object to pass under another shelf.
constexpr double kLowerOverEdge{0.01};

const Route kToFold{.poses = {kFoldedPose}, .isDirect = true};

[[nodiscard]] bool movesTorso(const JointPositions & start, const JointPositions & end)
{
  return start.at(kTorsoJoint) != end.at(kTorsoJoint);
}

[[nodiscard]] JointPositions withoutTorso(JointPositions joints)
{
  joints.erase(kTorsoJoint);
  return joints;
}

}  // namespace

Place::Place(
  ArmController & arms, GripperController & grippers, SceneEditor & scene, NamedPoses poses,
  ManipulationConfig config)
: m_arms{arms}, m_grippers{grippers}, m_scene{scene}, m_config{std::move(config)},
  m_toSurface{closeRoute(m_config)}, m_motions{arms, std::move(poses), m_config}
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
    toString(side).c_str(), plan->edge.at(kTorsoJoint), plan->torso);

  outcome = lower(*plan, side, onStep, shouldStop);
  if (!isDone(outcome)) {
    if (outcome.code != ManipulationOutcome::PREEMPTED) {
      std::ignore = m_scene.allowContact(side, false);
      std::ignore = plan->lineIn ? m_arms.execute(reversed(*plan->lineIn), shouldStop) :
        reach(plan->above, plan->edge, side, shouldStop, m_config.carrySpeed);
      std::ignore =
        m_motions.goAlong(reversed(m_toSurface), side, shouldStop, m_config.carrySpeed);
    }
    return outcome;
  }

  onStep("release");
  // Closing again does not move the fingers unless the object is gone.
  const auto angle = m_grippers.close(side, shouldStop);
  const bool isGone = angle && *angle < m_config.closedAngle;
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
    const double torsoAbove = std::max(torso + m_config.lift, torsoToCarry(posture, spot.z()));
    if (torsoAbove > kHighestTorso + kSameHeight) {
      continue;
    }
    Eigen::Vector3d shoulder = posture.shoulders.at(side);
    shoulder.z() += torso - posture.torso;
    const auto placements =
      planPlacements(object.box, object.opening, spot, shoulder, m_config.drop);
    for (const Grasp & placement : placements) {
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
  const auto & overEdge = m_toSurface.poses.back();
  const auto joints =
    m_arms.solveIk(side, placement.frame, m_motions.jointsAt(overEdge, side, torso));
  if (!joints) {
    return std::nullopt;
  }
  const double lifted = torso + m_config.lift;
  const double torsoOver = torsoAbove - lifted < kDownOnTheWay ? torsoAbove : lifted;
  auto plan = planOver(placement, side, torso, *joints, torsoOver);
  if (!plan) {
    return std::nullopt;
  }
  plan->edge = m_motions.jointsAt(overEdge, side, torsoAbove);
  if (isFree(*plan, side) && canReach(plan->edge, plan->above, side) &&
    canReach(plan->behind, plan->edge, side))
  {
    return plan;
  }
  plan = checkLine(placement, side, torso, torsoAbove - kLowerOverEdge);
  if (!plan) {
    outcome =
      makeOutcome(ManipulationOutcome::PLAN_FAILED, "something is in the way of every place");
  }
  return plan;
}

std::optional<Place::Plan> Place::checkLine(
  const Grasp & placement, Side side, double torso, double torsoAbove)
{
  std::ignore = m_scene.allowContact(side, false);
  const auto edge = m_motions.jointsAt(m_toSurface.poses.back(), side, torsoAbove);
  const double torsoOver = torso + m_config.lift;
  const auto hand = m_arms.handAt(side, edge);
  if (!hand || torsoOver >= torsoAbove) {
    return std::nullopt;
  }
  auto lineIn = m_arms.planLineWithTorso(
    side, edge, movedBy(placement.frame, m_config.lift * Eigen::Vector3d::UnitZ()), torsoOver);
  if (!lineIn) {
    return std::nullopt;
  }
  auto plan = planOver(placement, side, torso, lastPoint(*lineIn), torsoOver);
  if (!plan) {
    return std::nullopt;
  }
  plan->edge = edge;
  plan->lineIn = std::move(lineIn);
  if (!isFree(*plan, side)) {
    return std::nullopt;
  }
  plan->lineOut = m_arms.planLineWithTorso(side, plan->behind, *hand, torsoAbove);
  return plan->lineOut ? plan : std::nullopt;
}

std::optional<Place::Plan> Place::planOver(
  const Grasp & placement, Side side, double torso, JointPositions joints, double torsoOver)
{
  std::ignore = m_scene.allowContact(side, true);
  joints[kTorsoJoint] = torso;
  auto back = m_arms.planLine(
    side, joints, movedBy(placement.frame, -m_config.approach * placement.approach), true);
  if (!back) {
    return std::nullopt;
  }
  auto behind = lastPoint(*back);
  behind[fingerJoint(side)] = placement.opening;
  joints[kTorsoJoint] = behind[kTorsoJoint] = torsoOver;
  return Plan{
    .torso = torso, .above = std::move(joints), .behind = std::move(behind),
    .back = std::move(*back)};
}

bool Place::isFree(const Plan & plan, Side side)
{
  // The way back too, before moving anything: with the object still in the hand
  // there is even less room.
  const JointTarget down{.group = "torso", .positions = {{kTorsoJoint, plan.torso}}};
  const JointTarget up{
    .group = "torso", .positions = {{kTorsoJoint, plan.above.at(kTorsoJoint)}}};
  auto behind = plan.behind;
  behind[kTorsoJoint] = plan.torso;
  std::ignore = m_scene.allowContact(side, true);
  const bool isFreeOver =
    m_arms.canMove(plan.above, down, false) && m_arms.canMove(behind, up, false);
  std::ignore = m_scene.allowContact(side, false);
  const auto & poses = m_toSurface.poses;
  const Route fromBody{.poses = {poses.begin() + 1, poses.end()}, .isDirect = true};
  const double torsoAbove = plan.edge.at(kTorsoJoint);
  return isFreeOver && m_motions.isFree(
    m_motions.jointsAt(poses.front(), side, torsoAbove), fromBody, side, torsoAbove);
}

ManipulationOutcome Place::lower(
  const Plan & plan, Side side, const OnStep & onStep, const ShouldStop & shouldStop)
{
  // The torso first: with it down, the arm touches the base in carry.
  auto outcome = m_motions.moveTorso(plan.edge.at(kTorsoJoint), shouldStop);
  if (isDone(outcome)) {
    outcome = m_motions.goAlong(m_toSurface, side, shouldStop, m_config.carrySpeed);
  }
  if (isDone(outcome)) {
    outcome = plan.lineIn ? m_arms.execute(*plan.lineIn, shouldStop) :
      reach(plan.edge, plan.above, side, shouldStop, m_config.carrySpeed);
  }
  if (isDone(outcome)) {
    onStep("lower");
    std::ignore = m_scene.allowContact(side, true);
    outcome = m_motions.moveTorso(plan.torso, shouldStop);
  }
  return outcome;
}

ManipulationOutcome Place::reach(
  const JointPositions & start, const JointPositions & end, Side side,
  const ShouldStop & shouldStop, double speed)
{
  return movesTorso(start, end) ?
         m_arms.moveWithTorso(start, {.group = kUpperBody, .positions = end}, shouldStop) :
         m_arms.moveDirectly(targetOf(side, withoutTorso(end)), shouldStop, speed);
}

bool Place::canReach(const JointPositions & start, const JointPositions & end, Side side)
{
  return movesTorso(start, end) ?
         m_arms.canMoveWithTorso(start, {.group = kUpperBody, .positions = end}) :
         m_arms.canMove(start, targetOf(side, withoutTorso(end)), true);
}

ManipulationOutcome Place::retreat(
  const Plan & plan, Side side, const ShouldStop & shouldStop)
{
  auto outcome = m_arms.execute(plan.back, shouldStop);
  if (isDone(outcome)) {
    outcome = m_motions.moveTorso(plan.above.at(kTorsoJoint), shouldStop);
  }
  if (isDone(outcome)) {
    outcome = plan.lineOut ? m_arms.execute(*plan.lineOut, shouldStop) :
      reach(plan.behind, plan.edge, side, shouldStop, 1.0);
  }
  if (isDone(outcome)) {
    outcome = m_motions.goAlong(reversed(m_toSurface), side, shouldStop);
  }
  if (isDone(outcome)) {
    m_grippers.rest(side);
    // Not as close to the body as carry: if the table does not let it, it stays.
    std::ignore = m_motions.goAlong(kToFold, side, shouldStop);
  }
  return shouldStop() ? makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") : outcome;
}

}  // namespace justina_manipulation
