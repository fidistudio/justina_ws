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

constexpr auto kFoldedPose = "navigate";
constexpr auto kRaisedPose = "raised";
constexpr auto kEdgePose = "over_edge";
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
constexpr std::array kTorsoHeights{0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3};
constexpr double kShoulderAbove{0.25};    // m over the object: there the arm folds best
constexpr double kWorthMoving{0.05};      // m; the torso is slow
// m of the shoulder over the surface so what the hand holds passes over it, in
// the pose over_edge, and of the torso so the arm does not touch the base in carry.
constexpr double kShoulderOverSurface{0.41};
constexpr double kLowestCarry{0.20};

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

/// First the closest to the best one, so the torso goes down no more than it has
/// to. Where it is now has some advantage.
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

[[nodiscard]] JointTarget targetOf(Side side, const JointPositions & arm)
{
  return {.group = "arm_" + toString(side), .positions = arm};
}

[[nodiscard]] bool isDone(const ManipulationOutcome & outcome)
{
  return outcome.code == ManipulationOutcome::SUCCEEDED;
}

}  // namespace

// Close to the body, the way back in reverse: up behind the edge of the table and
// then over it.
const Pick::Route Pick::kCloseRoute{.poses = {kCarryPose, kEdgePose}, .isDirect = true};
// The arm opens to the side, up to 25 cm out of the body.
const Pick::Route Pick::kOpenRoute{.poses = {kRaisedPose}, .isDirect = false};

Pick::Pick(
  ArmController & arms, GripperController & grippers, SceneEditor & scene, NamedPoses poses)
: m_arms{arms}, m_grippers{grippers}, m_scene{scene}, m_poses{std::move(poses)}
{
}

ManipulationOutcome Pick::run(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture,
  bool mayOpenArm, const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop)
{
  if (sides.empty()) {
    return makeOutcome(ManipulationOutcome::ARM_BUSY, "the arm already holds something");
  }
  onStep("approach");
  const Route route = mayOpenArm ? kOpenRoute : kCloseRoute;
  auto outcome = makeOutcome(
    ManipulationOutcome::NO_IK, "no free arm can hold the object from where the robot is");
  const double surface = object.pose.translation().z() - 0.5 * object.size.z();
  const double torsoToCarry = std::clamp(
    posture.torso + surface + kShoulderOverSurface - posture.shoulders.at(sides.front()).z(),
    kLowestCarry, kTorsoHeights.back());
  double torso = posture.torso;
  int tries = 0;
  std::map<std::pair<Side, double>, bool> areFree;
  for (const Candidate & candidate : listCandidates(object, sides, posture)) {
    if (shouldStop()) {
      outcome = makeOutcome(ManipulationOutcome::PREEMPTED, "canceled");
      break;
    }
    const auto [free, isNew] = areFree.try_emplace({candidate.side, candidate.torso}, false);
    if (isNew) {
      free->second = isFree(route, candidate.side, candidate.torso);
    }
    const auto back =
      free->second ? findLine(route, object, candidate) : std::optional<RobotTrajectory>{};
    // Look for the whole way before moving anything.
    const bool isBlocked = !free->second ||
      (back && !canGoInFront(route, candidate, lastPoint(*back)));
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
      object, candidate.side, candidate.torso, torsoToCarry,
      std::abs(candidate.torso - torso) > kSameHeight, candidate.grasp, *back, route};
    RCLCPP_INFO(
      kLogger, "%s arm, torso from %.2f to %.2f m",
      toString(plan.side).c_str(), torso, plan.torso);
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
    RCLCPP_WARN(kLogger, "%s: trying another grasp", outcome.message.c_str());
    torso = candidate.torso;
  }
  m_scene.removeSurface();
  return outcome;
}

std::vector<Pick::Candidate> Pick::listCandidates(
  const Box & object, const std::vector<Side> & sides, const RobotPosture & posture)
{
  std::vector<Candidate> candidates;
  const double best = posture.torso + object.pose.translation().z() + kShoulderAbove -
    posture.shoulders.at(sides.front()).z();
  for (const double torso : torsoHeights(posture.torso, best)) {
    for (const Side side : sides) {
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

std::optional<RobotTrajectory> Pick::findLine(
  const Route & route, const Box & object, const Candidate & candidate)
{
  const auto & [side, torso, grasp] = candidate;
  if (!m_scene.add(side, object) || !m_scene.allowContact(side, true)) {
    return std::nullopt;
  }
  // The search begins where the route ends, to find a grasp close to it.
  auto seed = m_poses.find(route.poses.back(), side).value().positions;
  seed[kTorsoJoint] = torso;
  auto joints = m_arms.solveIk(side, grasp.frame, seed);
  if (!joints) {
    return std::nullopt;
  }
  (*joints)[kTorsoJoint] = torso;
  const bool canTorsoLift = torso + kLift <= kTorsoHeights.back();
  if (!canTorsoLift && !m_arms.planLine(
      side, *joints, movedBy(grasp.frame, kLift * Eigen::Vector3d::UnitZ()), false))
  {
    return std::nullopt;
  }
  return m_arms.planLine(
    side, *joints, movedBy(grasp.frame, -kApproach * grasp.approach), true);
}

bool Pick::isFree(const Route & route, Side side, double torso)
{
  auto joints = m_poses.find(kFoldedPose, side).value().positions;
  joints[kTorsoJoint] = torso;
  for (const auto & pose : route.poses) {
    const auto target = m_poses.find(pose, side).value();
    if (!m_arms.canMove(joints, target, route.isDirect)) {
      return false;
    }
    for (const auto & [joint, position] : target.positions) {
      joints[joint] = position;
    }
  }
  return true;
}

bool Pick::canGoInFront(
  const Route & route, const Candidate & candidate, const JointPositions & before)
{
  const auto & [side, torso, grasp] = candidate;
  // Until the last centimetres the gripper avoids the object as anything else.
  std::ignore = m_scene.allowContact(side, false);
  auto joints = m_poses.find(route.poses.back(), side).value().positions;
  joints[kTorsoJoint] = torso;
  joints[fingerJoint(side)] = grasp.opening;
  return m_arms.canMove(joints, targetOf(side, before), route.isDirect);
}

ManipulationOutcome Pick::grasp(
  const Plan & plan, const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop)
{
  auto outcome = goInFront(plan, shouldStop);
  const bool isInFront = isDone(outcome);
  if (isInFront) {
    outcome = m_arms.execute(reversed(plan.back), shouldStop);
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
    std::ignore = fold(plan.side, shouldStop);
  }
  m_scene.remove(plan.side);
  return outcome;
}

ManipulationOutcome Pick::goInFront(const Plan & plan, const ShouldStop & shouldStop)
{
  // The torso first, with the arm folded: it is slow and both arms share it.
  if (plan.hasToMoveTorso) {
    if (const auto outcome = moveTorso(plan.torso, shouldStop); !isDone(outcome)) {
      return outcome;
    }
  }
  const auto move = [&](const JointTarget & target) {
      return plan.route.isDirect ?
             m_arms.moveDirectly(target, shouldStop) : m_arms.moveTo(target, shouldStop);
    };
  for (const auto & pose : plan.route.poses) {
    if (const auto outcome = move(m_poses.find(pose, plan.side).value()); !isDone(outcome)) {
      return outcome;
    }
  }
  if (!m_grippers.open(plan.side, plan.grasp.opening, shouldStop)) {
    return shouldStop() ?
           makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
           makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
  }
  const auto outcome = move(targetOf(plan.side, lastPoint(plan.back)));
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
    outcome = moveTorso(std::max(plan.torso, plan.torsoToCarry), shouldStop);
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
  outcome = isLifted ? bringBack(plan.side, shouldStop) : fold(plan.side, shouldStop);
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

ManipulationOutcome Pick::bringBack(Side side, const ShouldStop & shouldStop)
{
  for (const std::string pose : {kEdgePose, kCarryPose}) {
    const auto target = m_poses.find(pose, side).value();
    auto outcome = m_arms.moveDirectly(target, shouldStop, kCarrySpeed);
    if (!isDone(outcome) && outcome.code != ManipulationOutcome::PREEMPTED) {
      RCLCPP_WARN(
        kLogger, "no direct way to %s (%s): looking for another", pose.c_str(),
        outcome.message.c_str());
      outcome = m_arms.moveTo(target, shouldStop, kCarrySpeed);
    }
    if (!isDone(outcome)) {
      return outcome;
    }
  }
  return makeOutcome(ManipulationOutcome::SUCCEEDED);
}

ManipulationOutcome Pick::fold(Side side, const ShouldStop & shouldStop)
{
  // From the first of these poses that it can reach, which depends on where it is.
  for (const std::string pose : {kFoldedPose, kEdgePose, kCarryPose, kFoldedPose}) {
    const auto direct = m_arms.moveDirectly(m_poses.find(pose, side).value(), shouldStop);
    const bool isFolded = isDone(direct) && pose == kFoldedPose;
    if (isFolded || direct.code == ManipulationOutcome::PREEMPTED) {
      return direct;
    }
  }
  auto outcome = moveToPose(side, kFoldedPose, shouldStop);
  if (isDone(outcome) || outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  outcome = moveToPose(side, kRaisedPose, shouldStop);
  return isDone(outcome) ? moveToPose(side, kFoldedPose, shouldStop) : outcome;
}

ManipulationOutcome Pick::moveTorso(double height, const ShouldStop & shouldStop)
{
  return m_arms.moveTo({.group = "torso", .positions = {{kTorsoJoint, height}}}, shouldStop);
}

ManipulationOutcome Pick::moveToPose(
  Side side, const std::string & pose, const ShouldStop & shouldStop)
{
  return m_arms.moveTo(m_poses.find(pose, side).value(), shouldStop);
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
