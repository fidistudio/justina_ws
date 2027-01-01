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

#include "justina_manipulation/arm_motions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <utility>

#include "rclcpp/logging.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;

constexpr double kWristToGrasp{0.23};     // m from arm_<side>_6_link to the grasping frame
constexpr double kShoulderToWrist{0.42};  // m with the arm stretched
constexpr std::array kTorsoHeights{0.0, 0.05, 0.1, 0.15, 0.2, 0.25, kHighestTorso};
constexpr double kShoulderAbove{0.25};    // m over the object: there the arm folds best
constexpr double kWorthMoving{0.05};      // m; the torso is slow
// m of the shoulder over the surface so what the hand holds passes over it, in
// the pose over_edge, and of the torso so the arm does not touch the base in carry.
constexpr double kShoulderOverSurface{0.41};
constexpr double kLowestCarry{0.20};

}  // namespace

bool isDone(const ManipulationOutcome & outcome)
{
  return outcome.code == ManipulationOutcome::SUCCEEDED;
}

Eigen::Isometry3d movedBy(Eigen::Isometry3d pose, const Eigen::Vector3d & motion)
{
  pose.pretranslate(motion);
  return pose;
}

JointTarget targetOf(Side side, const JointPositions & arm)
{
  return {.group = "arm_" + toString(side), .positions = arm};
}

bool isInReach(const Grasp & grasp, const Eigen::Vector3d & shoulder)
{
  const Eigen::Vector3d wrist = grasp.frame.translation() - kWristToGrasp * grasp.approach;
  return (wrist - shoulder).norm() < kShoulderToWrist;
}

std::vector<double> torsoHeights(const RobotPosture & posture, double height)
{
  // First the closest to the best one, so the torso goes down no more than it has
  // to. Where it is now has some advantage.
  const double now = posture.torso;
  const double best = now + height + kShoulderAbove - posture.shoulders.begin()->second.z();
  std::vector<double> heights{now};
  std::ranges::copy_if(
    kTorsoHeights, std::back_inserter(heights),
    [now](double torso) {return std::abs(torso - now) > kSameHeight;});
  std::ranges::sort(
    heights, {}, [now, best](double torso) {
      return std::abs(torso - best) - (torso == now ? kWorthMoving : 0.0);
    });
  return heights;
}

std::vector<double> heightsNear(double torso)
{
  std::vector<double> heights{kTorsoHeights.begin(), kTorsoHeights.end()};
  std::ranges::stable_sort(
    heights, {}, [torso](double height) {return std::abs(height - torso);});
  return heights;
}

Route closeRoute(const ManipulationConfig & config)
{
  return {.poses = config.closeRoute, .isDirect = true};
}

Route openRoute(const ManipulationConfig & config)
{
  return {.poses = config.openRoute, .isDirect = false};
}

Route reversed(Route route)
{
  std::ranges::reverse(route.poses);
  return route;
}

double torsoToCarry(const RobotPosture & posture, double surface)
{
  const double shoulder = posture.shoulders.begin()->second.z();
  return std::clamp(
    posture.torso + surface + kShoulderOverSurface - shoulder, kLowestCarry, kHighestTorso);
}

ArmMotions::ArmMotions(ArmController & arms, NamedPoses poses, ManipulationConfig config)
: m_arms{arms}, m_poses{std::move(poses)}, m_config{std::move(config)}
{
}

JointTarget ArmMotions::poseOf(const std::string & pose, Side side) const
{
  return m_poses.find(pose, side).value();
}

JointPositions ArmMotions::jointsAt(const std::string & pose, Side side, double torso) const
{
  auto joints = poseOf(pose, side).positions;
  joints[kTorsoJoint] = torso;
  return joints;
}

bool ArmMotions::isFree(
  JointPositions start, const Route & route, Side side, double torso)
{
  start[kTorsoJoint] = torso;
  return std::ranges::all_of(
    route.poses, [&](const std::string & pose) {
      const bool canMove = m_arms.canMove(start, poseOf(pose, side), route.isDirect);
      start = jointsAt(pose, side, torso);
      return canMove;
    });
}

ManipulationOutcome ArmMotions::goAlong(
  const Route & route, Side side, const ShouldStop & shouldStop, double speed)
{
  for (const auto & pose : route.poses) {
    const auto target = poseOf(pose, side);
    const auto outcome = route.isDirect ?
      m_arms.moveDirectly(target, shouldStop, speed) : m_arms.moveTo(target, shouldStop, speed);
    if (!isDone(outcome)) {
      return outcome;
    }
  }
  return makeOutcome(ManipulationOutcome::SUCCEEDED);
}

ManipulationOutcome ArmMotions::carryThrough(
  const std::vector<std::string> & poses, Side side, const ShouldStop & shouldStop)
{
  for (const auto & pose : poses) {
    const auto target = poseOf(pose, side);
    auto outcome = m_arms.moveDirectly(target, shouldStop, m_config.carrySpeed);
    if (!isDone(outcome) && outcome.code != ManipulationOutcome::PREEMPTED) {
      RCLCPP_WARN(
        rclcpp::get_logger("manipulation"), "no direct way to %s (%s): looking for another",
        pose.c_str(), outcome.message.c_str());
      outcome = m_arms.moveTo(target, shouldStop, m_config.carrySpeed);
    }
    if (!isDone(outcome)) {
      return outcome;
    }
  }
  return makeOutcome(ManipulationOutcome::SUCCEEDED);
}

ManipulationOutcome ArmMotions::fold(Side side, const ShouldStop & shouldStop)
{
  // From the first of these poses that it can reach, which depends on where it is.
  std::vector<std::string> poses = reversed(closeRoute(m_config)).poses;
  poses.insert(poses.begin(), kFoldedPose);
  poses.emplace_back(kFoldedPose);
  for (const std::string & pose : poses) {
    const auto direct = m_arms.moveDirectly(poseOf(pose, side), shouldStop);
    const bool isFolded = isDone(direct) && pose == kFoldedPose;
    if (isFolded || direct.code == ManipulationOutcome::PREEMPTED) {
      return direct;
    }
  }
  auto outcome = m_arms.moveTo(poseOf(kFoldedPose, side), shouldStop);
  if (isDone(outcome) || outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  outcome = goAlong(reversed(openRoute(m_config)), side, shouldStop);
  return isDone(outcome) ? m_arms.moveTo(poseOf(kFoldedPose, side), shouldStop) : outcome;
}

ManipulationOutcome ArmMotions::moveTorso(double height, const ShouldStop & shouldStop)
{
  return m_arms.moveTo({.group = "torso", .positions = {{kTorsoJoint, height}}}, shouldStop);
}

ManipulationOutcome ArmMotions::moveLine(
  Side side, const Eigen::Isometry3d & end, const ShouldStop & shouldStop)
{
  const auto line = m_arms.planLine(side, {}, end, false);
  return line ?
         m_arms.execute(*line, shouldStop) :
         makeOutcome(ManipulationOutcome::PLAN_FAILED, "the arm cannot move in a straight line");
}

}  // namespace justina_manipulation
