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

#ifndef JUSTINA_MANIPULATION__GRASP_PLANNER_HPP_
#define JUSTINA_MANIPULATION__GRASP_PLANNER_HPP_

#include <Eigen/Geometry>

#include <vector>

#include "justina_manipulation/manipulation_config.hpp"

namespace justina_manipulation
{

/// An upright object: the z axis of its pose points up.
struct Box
{
  Eigen::Isometry3d pose;
  Eigen::Vector3d size;
};

/// One way to hold an object.
struct Grasp
{
  Eigen::Isometry3d frame;   // of gripper_<side>_grasping_frame, holding the object
  Eigen::Vector3d approach;  // where the gripper advances, a unit vector
  double opening;            // angle of the fingers before closing, rad
};

/// Proposes ways to hold an object, from its box and the shape of the gripper.
/// It does not know the arm behind the gripper, nor what is around the object
/// but the surface under it.
///
/// Everything is in the same frame, with z up. The shoulder says from which
/// side the arm comes. The best grasps go first: from the front for what stands
/// up, from above for what is low. Empty if the object is too wide.
[[nodiscard]] std::vector<Grasp> planGrasps(
  const Box & object, const Eigen::Vector3d & shoulder, const GraspConfig & config = {});

/// The ways to leave upright on a surface what a gripper holds, best first: the
/// same grasp turned around the vertical. `held` is in the grasping frame and
/// `spot` is where its base goes; the hand lets go `drop` metres over it. approach is
/// that of the empty hand, which leaves the other way.
[[nodiscard]] std::vector<Grasp> planPlacements(
  const Box & held, double opening, const Eigen::Vector3d & spot,
  const Eigen::Vector3d & shoulder, double drop);

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__GRASP_PLANNER_HPP_
