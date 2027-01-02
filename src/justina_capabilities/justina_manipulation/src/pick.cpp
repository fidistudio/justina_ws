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
#include <cmath>
#include <map>
#include <tuple>
#include <utility>

#include "rclcpp/logging.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;
using moveit_msgs::msg::RobotTrajectory;

const rclcpp::Logger kLogger{rclcpp::get_logger("pick")};

constexpr double kMinClosing{0.05};  // rad that the fingers close, at least, if they work

}  // namespace

Pick::Pick(
  ArmController & arms, GripperController & grippers, SceneEditor & scene, NamedPoses poses,
  ManipulationConfig config)
: m_arms{arms}, m_grippers{grippers}, m_scene{scene}, m_config{std::move(config)},
  m_motions{arms, std::move(poses), m_config}
{
}

ManipulationOutcome Pick::run(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture,
  bool mayOpenArm, const OnStep & onStep, const OnHeld & onHeld,
  const ShouldStop & shouldStop)
{
  if (sides.empty()) {
    return makeOutcome(ManipulationOutcome::ARM_BUSY, "the arm already holds something");
  }
  const Route route = mayOpenArm ? openRoute(m_config) : closeRoute(m_config);
  auto outcome = makeOutcome(
    ManipulationOutcome::NO_IK, "no free arm can hold the object from where the robot is");
  const double surface = object.pose.translation().z() - 0.5 * object.size.z();
  const double torsoToPass = torsoToCarry(posture, surface);
  int tries = 0;
  std::map<std::pair<Side, double>, bool> areFree;
  for (const Candidate & candidate : listCandidates(object, sides, posture, torsoToPass)) {
    if (shouldStop()) {
      outcome = makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
      break;
    }
    const double torsoAbove = std::max(candidate.torso, torsoToPass);
    const auto [free, isNew] = areFree.try_emplace({candidate.side, torsoAbove}, false);
    if (isNew) {
      free->second = m_motions.isFree({}, route, candidate.side, torsoAbove);
    }
    const auto back =
      free->second ? findLine(route, object, candidate) : std::optional<RobotTrajectory>{};
    // Look for the whole way before moving anything.
    const bool isBlocked = !free->second ||
      (back && !canGoInFront(route, candidate, torsoAbove, lastPoint(*back)));
    if (isBlocked && outcome.code == ManipulationOutcome::NO_IK) {
      outcome = makeOutcome(
        ManipulationOutcome::PLAN_FAILED, mayOpenArm ?
        "something is in the way of the arm" :
        "the arm cannot get there close to the body");
      outcome.arm_used = toString(candidate.side) + "_arm";
    }
    if (isBlocked || !back) {
      m_scene.remove(candidate.side);
      continue;
    }
    const Plan plan{
      object, candidate.side, torsoAbove, candidate.torso, candidate.grasp, *back, route};
    RCLCPP_INFO(
      kLogger, "%s arm, torso at %.2f m and then at %.2f m",
      toString(plan.side).c_str(), plan.torsoAbove, plan.torso);
    onStep("approach", plan.side);
    bool isHeld = false;
    outcome = grasp(
      plan, onStep, [&](Side side, const HeldObject & held) {
        isHeld = true;
        onHeld(side, held);
      }, shouldStop);
    outcome.arm_used = toString(plan.side) + "_arm";
    // MoveIt may not find the way to a grasp that looked good: try another one.
    const bool isWayBlocked = outcome.code == ManipulationOutcome::PLAN_FAILED ||
      outcome.code == ManipulationOutcome::COLLISION;
    if (isHeld || !isWayBlocked || ++tries == m_config.graspTries) {
      break;
    }
    RCLCPP_WARN(kLogger, "%s: trying another grasp", outcome.message.c_str());
  }
  m_scene.removeSurface();
  return outcome;
}

std::vector<Pick::Candidate> Pick::listCandidates(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture,
  double torsoToPass) const
{
  std::vector<Candidate> candidates;
  // The torso is slow, and what it goes down it has to go up again.
  for (const double torso : heightsNear(torsoToPass)) {
    for (const Side side : sides) {
      Eigen::Vector3d shoulder = posture.shoulders.at(side);
      shoulder.z() += torso - posture.torso;
      for (const Grasp & grasp : planGrasps(object, shoulder, m_config.grasp)) {
        if (isInReach(grasp, shoulder)) {
          candidates.push_back({side, torso, grasp});
        }
      }
    }
  }
  return candidates;
}

std::optional<RobotTrajectory> Pick::findLine(
  const Route & route, const Box & object, const Candidate & candidate)
{
  const auto & [side, torso, grasp] = candidate;
  if (!m_scene.add(side, object) || !m_scene.allowContact(side, true)) {
    return std::nullopt;
  }
  // The search begins where the route ends, to find a grasp close to it.
  const auto seed = m_motions.jointsAt(route.poses.back(), side, torso);
  auto joints = m_arms.solveIk(side, grasp.frame, seed);
  if (!joints) {
    return std::nullopt;
  }
  (*joints)[kTorsoJoint] = torso;
  const bool canTorsoLift = torso + m_config.lift <= kHighestTorso;
  if (!canTorsoLift && !m_arms.planLine(
      side, *joints, movedBy(grasp.frame, m_config.lift * Eigen::Vector3d::UnitZ()), false))
  {
    return std::nullopt;
  }
  return m_arms.planLine(
    side, *joints, movedBy(grasp.frame, -m_config.approach * grasp.approach), true);
}

bool Pick::canGoInFront(
  const Route & route, const Candidate & candidate, double torsoAbove,
  const JointPositions & before)
{
  const auto & [side, torso, grasp] = candidate;
  // Until the last centimetres the gripper avoids the object as anything else.
  std::ignore = m_scene.allowContact(side, false);
  auto joints = m_motions.jointsAt(route.poses.back(), side, torsoAbove);
  joints[fingerJoint(side)] = grasp.opening;
  if (!m_arms.canMove(joints, targetOf(side, before), route.isDirect)) {
    return false;
  }
  for (const auto & [joint, position] : before) {
    joints[joint] = position;
  }
  return m_arms.canMove(
    joints, {.group = "torso", .positions = {{kTorsoJoint, torso}}}, false);
}

ManipulationOutcome Pick::grasp(
  const Plan & plan, const OnStep & onStep, const OnHeld & onHeld,
  const ShouldStop & shouldStop)
{
  auto outcome = goInFront(plan, shouldStop);
  const bool isInFront = isDone(outcome);
  if (isInFront) {
    outcome = m_arms.execute(reversed(plan.back), shouldStop);
  }
  if (isDone(outcome)) {
    onStep("grasp", plan.side);
    const auto angle = m_grippers.close(plan.side, shouldStop);
    if (shouldStop()) {
      // Nobody would know what is in the gripper.
      std::ignore = m_grippers.open(plan.side, plan.grasp.opening, neverStop);
      outcome = makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
    } else if (!angle || *angle > plan.grasp.opening - kMinClosing) {
      outcome = makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not close");
    } else if (*angle < m_config.closedAngle) {
      outcome = makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper closed on nothing");
    } else {
      // Before it moves, or Nav2 would see an obstacle on its way to the body.
      onHeld(
        plan.side, {
          .fingerAngle = *angle, .opening = plan.grasp.opening,
          .box = {plan.grasp.frame.inverse() * plan.object.pose, plan.object.size}});
      outcome = carry(plan, onStep, shouldStop);
      if (outcome.code == ManipulationOutcome::GRASP_FAILED) {
        m_scene.remove(plan.side);
      }
      return outcome;
    }
  }
  // After a cancellation the arm stays where it is.
  if (outcome.code != ManipulationOutcome::PREEMPTED) {
    if (isInFront) {
      goBack(plan, shouldStop);
    }
    if (isDone(m_motions.fold(plan.side, shouldStop))) {
      m_grippers.rest(plan.side);
    }
  }
  m_scene.remove(plan.side);
  return outcome;
}

ManipulationOutcome Pick::goInFront(const Plan & plan, const ShouldStop & shouldStop)
{
  // The torso first, with the arm folded: it is slow and both arms share it.
  if (const auto outcome = m_motions.moveTorso(plan.torsoAbove, shouldStop); !isDone(outcome)) {
    return outcome;
  }
  if (const auto outcome = m_motions.goAlong(plan.route, plan.side, shouldStop);
    !isDone(outcome))
  {
    return outcome;
  }
  if (!m_grippers.open(plan.side, plan.grasp.opening, shouldStop)) {
    return shouldStop() ?
           makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
           makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
  }
  auto outcome = goDown(plan, shouldStop);
  std::ignore = m_scene.allowContact(plan.side, true);
  return outcome;
}

ManipulationOutcome Pick::goDown(const Plan & plan, const ShouldStop & shouldStop)
{
  const auto before = lastPoint(plan.back);
  if (plan.route.isDirect) {
    // The hand is already over the table, so the torso need not wait for the arm.
    const auto edge = m_motions.jointsAt(plan.route.poses.back(), plan.side, plan.torsoAbove);
    const auto outcome = moveTogether(edge, before, plan.torso, shouldStop);
    if (outcome.code != ManipulationOutcome::PLAN_FAILED) {
      return outcome;
    }
  }
  const auto target = targetOf(plan.side, before);
  const auto outcome = plan.route.isDirect ?
    m_arms.moveDirectly(target, shouldStop) : m_arms.moveTo(target, shouldStop);
  return isDone(outcome) ? m_motions.moveTorso(plan.torso, shouldStop) : outcome;
}

ManipulationOutcome Pick::lift(const Plan & plan, const ShouldStop & shouldStop)
{
  const auto lifted = movedBy(plan.grasp.frame, m_config.lift * Eigen::Vector3d::UnitZ());
  if (const auto line = m_arms.planLine(plan.side, {}, lifted, false)) {
    auto start = lastPoint(reversed(*line));
    start[kTorsoJoint] = plan.torso;
    const auto outcome = moveTogether(start, lastPoint(*line), plan.torsoAbove, shouldStop);
    if (outcome.code != ManipulationOutcome::PLAN_FAILED) {
      return outcome;
    }
  }
  // First with the arm, which is fast. If one of them cannot, the other may be enough.
  const auto outcome = m_motions.moveLine(plan.side, lifted, shouldStop);
  return outcome.code == ManipulationOutcome::PREEMPTED ?
         outcome : m_motions.moveTorso(plan.torsoAbove, shouldStop);
}

ManipulationOutcome Pick::moveTogether(
  const JointPositions & start, JointPositions end, double torso, const ShouldStop & shouldStop)
{
  if (std::abs(torso - start.at(kTorsoJoint)) < kSameHeight) {
    return makeOutcome(ManipulationOutcome::PLAN_FAILED, "the torso is already there");
  }
  end[kTorsoJoint] = torso;
  return m_arms.moveWithTorso(
    start, {.group = kUpperBody, .positions = std::move(end)}, shouldStop);
}

ManipulationOutcome Pick::carry(
  const Plan & plan, const OnStep & onStep, const ShouldStop & shouldStop)
{
  onStep("lift", plan.side);
  std::ignore = m_scene.attach(plan.side, plan.object);
  auto outcome = lift(plan, shouldStop);
  std::ignore = m_scene.allowContact(plan.side, false);
  if (outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  // The camera does not see behind the hand, where the object was, and there it
  // would still be an obstacle.
  m_scene.lookAgain(plan.object);
  const bool isLifted = checkGrasp(plan.side, shouldStop);
  onStep("retreat", plan.side);
  if (!isLifted) {
    m_scene.remove(plan.side);
  }
  outcome = isLifted ?
    m_motions.carryThrough(reversed(closeRoute(m_config)).poses, plan.side, shouldStop) :
    m_motions.fold(plan.side, shouldStop);
  if (outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  if (!isLifted || !checkGrasp(plan.side, shouldStop)) {
    return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the object slipped off the gripper");
  }
  if (!isDone(outcome)) {
    outcome = makeOutcome(
      ManipulationOutcome::NOT_FOLDED,
      "it holds the object, but the arm cannot fold: " + outcome.message);
  }
  return outcome;
}

bool Pick::checkGrasp(Side side, const ShouldStop & shouldStop)
{
  // Closing again does not move the fingers unless the object is gone.
  const auto angle = m_grippers.close(side, shouldStop);
  return !angle || *angle > m_config.closedAngle;
}

void Pick::goBack(const Plan & plan, const ShouldStop & shouldStop)
{
  std::ignore = m_grippers.open(plan.side, plan.grasp.opening, shouldStop);
  const Eigen::Vector3d away =
    m_config.lift * Eigen::Vector3d::UnitZ() - m_config.approach * plan.grasp.approach;
  std::ignore = m_motions.moveLine(plan.side, movedBy(plan.grasp.frame, away), shouldStop);
  std::ignore = m_motions.moveTorso(plan.torsoAbove, shouldStop);
  std::ignore = m_scene.allowContact(plan.side, false);
  m_scene.lookAgain(plan.object);
}

}  // namespace justina_manipulation
