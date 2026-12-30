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

#ifndef JUSTINA_MANIPULATION__HANDOVER_HPP_
#define JUSTINA_MANIPULATION__HANDOVER_HPP_

#include <functional>
#include <string>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/arm_allocator.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/arm_motions.hpp"
#include "justina_manipulation/gripper_controller.hpp"
#include "justina_manipulation/hand_watcher.hpp"
#include "justina_manipulation/manipulation_config.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "justina_manipulation/scene_editor.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.hpp"

namespace justina_manipulation
{

// The poses of poses.yaml to receive a bag, where the arm stays while it carries it, and
// to leave it on the floor.
inline constexpr auto kHandoverPose = "handover";
inline constexpr auto kDropPose = "drop";

/// Receives a bag from a person and leaves it on the floor. The hand is on its side, with
/// one finger over the other: the handle hangs from the one below, and the one above
/// does not let it out. It never moves towards the person, who puts the bag in the hand.
class Handover
{
public:
  using Outcome = justina_interfaces::msg::ManipulationOutcome;

  /// Everything belongs to the caller and outlives it.
  Handover(
    rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, ArmController & arms,
    GripperController & grippers, SceneEditor & scene, NamedPoses poses,
    ManipulationConfig config);

  /// Called when a step begins: approach, ready, detected or close; drop has lower and
  /// release.
  using OnStep = std::function<void(const std::string &)>;

  /// Called when the hand has the bag.
  using OnHeld = std::function<void(const HeldObject &)>;

  /// Called when the hand is about to let the bag go.
  using OnReleased = std::function<void()>;

  /// Opens the hand in front of the robot and waits for a bag. It ends with TIMEOUT if
  /// nobody puts one there, and with
  /// GRASP_FAILED if the bag falls when the hand closes, twice.
  [[nodiscard]] Outcome receive(
    Side side, const OnStep & onStep, const OnHeld & onHeld, const ShouldStop & shouldStop);

  /// Takes the bag down and opens the hand. The arm stays there: the robot has to go back
  /// before folding it, or it would pull the handle.
  [[nodiscard]] Outcome drop(
    Side side, const OnStep & onStep, const OnReleased & onReleased,
    const ShouldStop & shouldStop);

private:
  /// Whether the bag is there without a break for that long.
  [[nodiscard]] bool staysInHand(
    const HandWatcher & watcher, const rclcpp::Duration & time,
    const ShouldStop & shouldStop) const;
  /// False if time is up or somebody canceled.
  [[nodiscard]] bool waitForBag(
    const HandWatcher & watcher, const OnStep & onStep, const ShouldStop & shouldStop) const;

  rclcpp_lifecycle::LifecycleNode & m_node;
  const tf2_ros::Buffer & m_tf;
  ArmController & m_arms;
  GripperController & m_grippers;
  SceneEditor & m_scene;
  NamedPoses m_poses;
  ManipulationConfig m_config;
  ArmMotions m_motions;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__HANDOVER_HPP_
