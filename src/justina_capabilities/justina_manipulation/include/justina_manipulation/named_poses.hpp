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

#ifndef JUSTINA_MANIPULATION__NAMED_POSES_HPP_
#define JUSTINA_MANIPULATION__NAMED_POSES_HPP_

#include <filesystem>
#include <map>
#include <optional>
#include <string>

namespace justina_manipulation
{

/// Which arms a Goal is about.
enum class Side { Both, Left, Right };

/// "left" or "right", as in the names of links, joints and controllers.
[[nodiscard]] inline std::string toString(Side side)
{
  return side == Side::Left ? "left" : "right";
}

/// Where the gripper holds things: it advances along -z and closes along y.
[[nodiscard]] inline std::string graspingFrame(Side side)
{
  return "gripper_" + toString(side) + "_grasping_frame";
}

/// Every pose of this package is in this frame: z up, x to the front.
constexpr auto kBaseFrame = "base_footprint";

/// The group of the poses that move the torso and both arms.
constexpr auto kUpperBody = "upper_body";
constexpr auto kTorsoJoint = "torso_joint";

/// Joint name -> position, in metres for the torso and radians for the rest.
using JointPositions = std::map<std::string, double>;

/// A group of the SRDF and where each of its joints goes.
struct JointTarget
{
  std::string group;
  JointPositions positions;
};

/// The fixed postures of justina_bringup/config/poses.yaml, without the head,
/// which belongs to Gaze.
class NamedPoses
{
public:
  /// Throws std::runtime_error if the file cannot be read or a pose moves
  /// something that is no group of the SRDF.
  explicit NamedPoses(const std::filesystem::path & file);

  /// Both means everything that the pose lists, the torso included; Left and
  /// Right, only that arm. std::nullopt if there is no such pose, or it does
  /// not say where that arm goes.
  [[nodiscard]] std::optional<JointTarget> find(const std::string & name, Side side) const;

private:
  /// Group (torso, arm_left or arm_right) -> positions of its joints.
  using Pose = std::map<std::string, JointPositions>;

  std::map<std::string, Pose> m_poses;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__NAMED_POSES_HPP_
