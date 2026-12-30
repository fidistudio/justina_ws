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

#include "justina_manipulation/handover.hpp"

#include <chrono>
#include <thread>
#include <utility>

#include "tf2_eigen/tf2_eigen.hpp"

namespace justina_manipulation
{

namespace
{

using justina_interfaces::msg::ManipulationOutcome;
using namespace std::chrono_literals;

constexpr double kOpenAngle{0.7};  // rad, some 17 cm between the fingers
constexpr auto kPollPeriod = 50ms;
constexpr auto kSteadyTime = 1s;   // the bag in the hand, and not passing by
constexpr auto kReleaseTime = 2s;  // for the person to let go: then the bag may fall
constexpr int kMaxTries{2};
constexpr auto kSlideTime = 1s;    // what the handle takes to leave the open hand

// The size of the bag, for the camera to leave it out, and where its center is under the
// hand, in metres.
const Eigen::Vector3d kBagSize{0.24, 0.36, 0.50};
constexpr double kBagUnderHand{0.22};

}  // namespace

Handover::Handover(
  rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, ArmController & arms,
  GripperController & grippers, SceneEditor & scene, NamedPoses poses, ManipulationConfig config)
: m_node{node}, m_tf{tf}, m_arms{arms}, m_grippers{grippers}, m_scene{scene},
  m_poses{std::move(poses)}, m_config{std::move(config)}, m_motions{arms, m_poses, m_config}
{
}

ManipulationOutcome Handover::receive(
  Side side, const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop)
{
  onStep("approach");
  const auto outcome = m_arms.moveTo(m_poses.find(kHandoverPose, side).value(), shouldStop);
  if (!isDone(outcome)) {
    return outcome;
  }
  const HandWatcher watcher{m_node, m_tf, side};
  double angle{0.0};
  for (int tries{0}; tries == 0 || !staysInHand(watcher, kReleaseTime, shouldStop); ++tries) {
    if (tries == kMaxTries) {
      return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the bag fell off the hand");
    }
    if (!m_grippers.open(side, kOpenAngle, shouldStop)) {
      return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
    }
    onStep("ready");
    if (!waitForBag(watcher, onStep, shouldStop)) {
      return shouldStop() ?
             makeOutcome(ManipulationOutcome::PREEMPTED, "canceled") :
             makeOutcome(ManipulationOutcome::TIMEOUT, "nobody put a bag in the hand");
    }
    onStep("close");
    const auto closed = m_grippers.close(side, shouldStop);
    if (!closed) {
      return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not answer");
    }
    angle = *closed;
  }

  HeldObject bag{
    .id = "bag", .fingerAngle = angle, .opening = kOpenAngle,
    .box = {.pose = Eigen::Isometry3d::Identity(), .size = kBagSize}, .isHanging = true};
  // It hangs upright from a hand that is on its side.
  const Eigen::Isometry3d hand = tf2::transformToEigen(
    m_tf.lookupTransform(kBaseFrame, graspingFrame(side), tf2::TimePointZero));
  bag.box.pose.linear() = hand.linear().transpose();
  bag.box.pose.translation() =
    hand.linear().transpose() * Eigen::Vector3d{0.0, 0.0, -kBagUnderHand};
  onHeld(bag);
  // What it saw of the bag and of the hand of the person is no obstacle any more.
  m_scene.forgetView();
  return outcome;
}

bool Handover::staysInHand(
  const HandWatcher & watcher, const rclcpp::Duration & time, const ShouldStop & shouldStop) const
{
  const auto clock = m_node.get_clock();
  const auto start = clock->now();
  while (watcher.seesBag() && !shouldStop()) {
    if (clock->now() - start >= time) {
      return true;
    }
    std::this_thread::sleep_for(kPollPeriod);
  }
  return false;
}

bool Handover::waitForBag(
  const HandWatcher & watcher, const OnStep & onStep, const ShouldStop & shouldStop) const
{
  const auto clock = m_node.get_clock();
  const auto deadline = clock->now() + rclcpp::Duration::from_seconds(m_config.handoverTimeout);
  while (!shouldStop() && clock->now() < deadline) {
    if (staysInHand(watcher, kSteadyTime, shouldStop)) {
      onStep("detected");
      if (staysInHand(
          watcher, rclcpp::Duration::from_seconds(m_config.closeDelay), shouldStop))
      {
        return true;
      }
    }
    std::this_thread::sleep_for(kPollPeriod);
  }
  return false;
}

ManipulationOutcome Handover::drop(
  Side side, const OnStep & onStep, const OnReleased & onReleased, const ShouldStop & shouldStop)
{
  onStep("lower");
  m_scene.forgetView();
  // The torso last: it takes the bag down straight.
  auto outcome = m_arms.moveDirectly(
    m_poses.find(kDropPose, side).value(), shouldStop, m_config.carrySpeed);
  if (isDone(outcome)) {
    outcome = m_motions.moveTorso(0.0, shouldStop);
  }
  if (outcome.code == ManipulationOutcome::PREEMPTED) {
    return outcome;
  }
  if (!isDone(outcome)) {
    // A tall bag reaches the floor before, and it stops the arm.
    RCLCPP_WARN(m_node.get_logger(), "it lets the bag go here: %s", outcome.message.c_str());
  }
  onStep("release");
  if (!m_grippers.open(side, kOpenAngle, shouldStop)) {
    return makeOutcome(ManipulationOutcome::GRASP_FAILED, "the gripper does not open");
  }
  onReleased();
  m_node.get_clock()->sleep_for(kSlideTime);
  return makeOutcome(ManipulationOutcome::SUCCEEDED);
}

}  // namespace justina_manipulation
