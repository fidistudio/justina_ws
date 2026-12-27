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

#ifndef JUSTINA_MANIPULATION__ARM_MOTIONS_HPP_
#define JUSTINA_MANIPULATION__ARM_MOTIONS_HPP_

#include <Eigen/Geometry>

#include <map>
#include <string>
#include <vector>

#include "justina_interfaces/msg/manipulation_outcome.hpp"
#include "justina_manipulation/arm_controller.hpp"
#include "justina_manipulation/grasp_planner.hpp"
#include "justina_manipulation/named_poses.hpp"

namespace justina_manipulation
{

// The poses of poses.yaml that Pick and Place go through.
inline constexpr auto kFoldedPose = "navigate";
inline constexpr auto kRaisedPose = "raised";
inline constexpr auto kEdgePose = "over_edge";
inline constexpr auto kCarryPose = "carry";
inline constexpr auto kTorsoJoint = "torso_joint";

inline constexpr double kHighestTorso{0.30};
inline constexpr double kApproach{0.07};    // m of the straight line to the object
inline constexpr double kLift{0.05};        // m between the object and the surface
inline constexpr double kSameHeight{0.01};  // m; the torso does not move for less
inline constexpr double kCarrySpeed{0.4};   // of the full speed, so the object does not slip

/// What the robot needs to know about itself before it moves an arm.
struct RobotPosture
{
  double torso;                               // m
  std::map<Side, Eigen::Vector3d> shoulders;  // in kBaseFrame
};

/// The poses that an arm goes through, and whether it moves straight from one to
/// the next.
struct Route
{
  std::vector<std::string> poses;
  bool isDirect;
};

[[nodiscard]] bool isDone(const justina_interfaces::msg::ManipulationOutcome & outcome);

[[nodiscard]] Eigen::Isometry3d movedBy(Eigen::Isometry3d pose, const Eigen::Vector3d & motion);

[[nodiscard]] JointTarget targetOf(Side side, const JointPositions & arm);

/// Quick check, to ask MoveIt only about what has a chance.
[[nodiscard]] bool isInReach(const Grasp & grasp, const Eigen::Vector3d & shoulder);

/// Where the torso may work with something at `height` (m), best first.
[[nodiscard]] std::vector<double> torsoHeights(const RobotPosture & posture, double height);

/// The torso for what the hand holds to pass over a surface in the pose over_edge.
[[nodiscard]] double torsoToCarry(const RobotPosture & posture, double surface);

/// The motions that Pick and Place share. They block until they end.
class ArmMotions
{
public:
  using Outcome = justina_interfaces::msg::ManipulationOutcome;

  /// The controller belongs to the caller and outlives it.
  ArmMotions(ArmController & arms, NamedPoses poses);

  /// The joints of the arm in a pose, with the torso at `torso`.
  [[nodiscard]] JointPositions jointsAt(
    const std::string & pose, Side side, double torso) const;

  /// Whether nothing is in the way of the poses of a route with the torso at `torso`,
  /// from `start`: joints that it does not name are where they are now.
  [[nodiscard]] bool isFree(
    JointPositions start, const Route & route, Side side, double torso);
  [[nodiscard]] Outcome goAlong(
    const Route & route, Side side, const ShouldStop & shouldStop, double speed = 1.0);
  /// Slowly through some poses with an object in the gripper, always with the same
  /// motions. If something is in the way of one of them, MoveIt looks for another
  /// way to the same place.
  [[nodiscard]] Outcome carryThrough(
    const std::vector<std::string> & poses, Side side, const ShouldStop & shouldStop);
  /// Folds the empty arm the way it came. If it cannot, MoveIt looks for another
  /// way, also through the raised pose.
  [[nodiscard]] Outcome fold(Side side, const ShouldStop & shouldStop);
  [[nodiscard]] Outcome moveTorso(double height, const ShouldStop & shouldStop);
  /// It does not look for collisions.
  [[nodiscard]] Outcome moveLine(
    Side side, const Eigen::Isometry3d & end, const ShouldStop & shouldStop);

private:
  [[nodiscard]] JointTarget poseOf(const std::string & pose, Side side) const;

  ArmController & m_arms;
  NamedPoses m_poses;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__ARM_MOTIONS_HPP_
