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

#ifndef JUSTINA_MANIPULATION__SCENE_EDITOR_HPP_
#define JUSTINA_MANIPULATION__SCENE_EDITOR_HPP_

#include <string>

#include "justina_manipulation/calls.hpp"
#include "justina_manipulation/grasp_planner.hpp"
#include "justina_manipulation/named_poses.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_srvs/srv/empty.hpp"

namespace justina_manipulation
{

/// Tells MoveIt about the object to pick. The rest of what is around comes
/// from the head camera (sensors_3d.yaml of justina_moveit_config), and MoveIt
/// takes the points of this object out of it.
///
/// Each arm has one object, named after its side. The methods return whether
/// MoveIt did it.
class SceneEditor
{
public:
  explicit SceneEditor(rclcpp_lifecycle::LifecycleNode & node);

  /// Puts the object in the scene as something to avoid.
  [[nodiscard]] bool add(Side side, const Box & object);

  /// Whether the gripper, and the object in it, may touch the object and what
  /// the camera sees: only for the last centimetres, which are a straight line.
  [[nodiscard]] bool allowContact(Side side, bool isAllowed);

  /// The object moves with the gripper from now on, with a margin around it.
  [[nodiscard]] bool attach(Side side, const Box & object);

  /// Takes the object out of the scene, held or not. The gripper may not touch
  /// anything any more.
  void remove(Side side);

  /// Forgets what the camera saw.
  void forgetView();

  /// Forgets what the camera saw and waits until it sees again. The arm hides
  /// part of the surface where the object was, so a slab takes its place.
  void lookAgain(const Box & object);

  /// Takes the slab of lookAgain out of the scene.
  void removeSurface();

private:
  /// Adds a box that does not move with the robot.
  [[nodiscard]] bool addBox(const std::string & name, const Box & box);
  void removeBox(const std::string & name);
  [[nodiscard]] bool apply(const moveit_msgs::msg::PlanningScene & difference);

  rclcpp::Clock::SharedPtr m_clock;
  rclcpp::CallbackGroup::SharedPtr m_callbackGroup;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr m_getScene;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr m_applyScene;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr m_clearOctomap;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__SCENE_EDITOR_HPP_
