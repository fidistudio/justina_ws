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

#include "justina_manipulation/scene_editor.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <iterator>
#include <memory>
#include <tuple>
#include <vector>

#include "moveit_msgs/msg/allowed_collision_matrix.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace justina_manipulation
{

namespace
{

using moveit_msgs::msg::AllowedCollisionMatrix;
using moveit_msgs::msg::CollisionObject;
using moveit_msgs::msg::PlanningScene;
using moveit_msgs::msg::PlanningSceneComponents;

constexpr auto kSurface = "surface";
constexpr double kSurfaceSide{0.30};       // m around where the object was
constexpr double kSurfaceThickness{0.05};  // m
constexpr std::chrono::seconds kTimeToSee{1};  // the octomap takes two clouds per second
constexpr auto kOctomap = "<octomap>";  // the name MoveIt gives to what the camera sees

[[nodiscard]] std::string objectName(Side side)
{
  return "object_" + toString(side);
}

[[nodiscard]] std::vector<std::string> gripperLinks(Side side)
{
  const std::string name = toString(side);
  return {
    "arm_" + name + "_6_link", "gripper_" + name + "_left_finger_link",
    "gripper_" + name + "_right_finger_link"};
}

[[nodiscard]] PlanningScene makeDifference()
{
  PlanningScene scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  return scene;
}

/// The row of a name in the matrix; it adds one if there is none.
[[nodiscard]] std::size_t rowOf(AllowedCollisionMatrix & matrix, const std::string & name)
{
  const auto found = std::ranges::find(matrix.entry_names, name);
  const auto row = static_cast<std::size_t>(std::distance(matrix.entry_names.begin(), found));
  if (found == matrix.entry_names.end()) {
    matrix.entry_names.push_back(name);
    for (auto & entry : matrix.entry_values) {
      entry.enabled.push_back(false);
    }
    matrix.entry_values.emplace_back().enabled.assign(matrix.entry_names.size(), false);
  }
  return row;
}

}  // namespace

SceneEditor::SceneEditor(rclcpp_lifecycle::LifecycleNode & node)
: m_clock{node.get_clock()},
  m_callbackGroup{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)},
  m_getScene{node.create_client<moveit_msgs::srv::GetPlanningScene>(
      "get_planning_scene", rclcpp::ServicesQoS{}, m_callbackGroup)},
  m_applyScene{node.create_client<moveit_msgs::srv::ApplyPlanningScene>(
      "apply_planning_scene", rclcpp::ServicesQoS{}, m_callbackGroup)},
  m_clearOctomap{node.create_client<std_srvs::srv::Empty>(
      "clear_octomap", rclcpp::ServicesQoS{}, m_callbackGroup)}
{
}

bool SceneEditor::add(Side side, const Box & object)
{
  return addBox(objectName(side), object);
}

bool SceneEditor::allowContact(Side side, bool isAllowed)
{
  // MoveIt only takes the whole matrix, so change the current one.
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  const auto response = callService(*m_getScene, request, *m_clock);
  if (!response) {
    return false;
  }
  auto scene = makeDifference();
  auto & matrix = scene.allowed_collision_matrix;
  matrix = response->scene.allowed_collision_matrix;

  const auto allow = [&matrix, isAllowed](const std::string & one, const std::string & other) {
      const auto row = rowOf(matrix, one);
      const auto column = rowOf(matrix, other);
      matrix.entry_values[row].enabled[column] = isAllowed;
      matrix.entry_values[column].enabled[row] = isAllowed;
    };
  allow(objectName(side), kOctomap);
  for (const auto & link : gripperLinks(side)) {
    allow(link, objectName(side));
    allow(link, kOctomap);
  }
  return apply(scene);
}

bool SceneEditor::attach(Side side)
{
  auto scene = makeDifference();
  auto & attached = scene.robot_state.attached_collision_objects.emplace_back();
  attached.link_name = graspingFrame(side);
  attached.object.id = objectName(side);
  attached.object.operation = CollisionObject::ADD;
  attached.touch_links = gripperLinks(side);
  return apply(scene);
}

void SceneEditor::remove(Side side)
{
  // First from the gripper, which leaves it in the world, and then from there.
  auto detach = makeDifference();
  auto & detached = detach.robot_state.attached_collision_objects.emplace_back();
  detached.object.id = objectName(side);
  detached.object.operation = CollisionObject::REMOVE;

  std::ignore = allowContact(side, false);
  // Either one fails when the object is not there, which is fine.
  std::ignore = apply(detach);
  removeBox(objectName(side));
}

void SceneEditor::lookAgain(const Box & object)
{
  // Not turned as the object, so no corner comes closer to the robot.
  Box surface{
    .pose = Eigen::Isometry3d::Identity(),
    .size = {kSurfaceSide, kSurfaceSide, kSurfaceThickness}};
  surface.pose.translation() = object.pose.translation() -
    0.5 * (object.size.z() + kSurfaceThickness) * Eigen::Vector3d::UnitZ();
  std::ignore = addBox(kSurface, surface);

  std::ignore =
    callService(*m_clearOctomap, std::make_shared<std_srvs::srv::Empty::Request>(), *m_clock);
  m_clock->sleep_for(kTimeToSee);
}

void SceneEditor::removeSurface()
{
  removeBox(kSurface);
}

bool SceneEditor::addBox(const std::string & name, const Box & box)
{
  auto scene = makeDifference();
  auto & added = scene.world.collision_objects.emplace_back();
  added.header.frame_id = kBaseFrame;
  added.id = name;
  added.operation = CollisionObject::ADD;
  added.pose = tf2::toMsg(box.pose);
  auto & shape = added.primitives.emplace_back();
  shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  shape.dimensions = {box.size.x(), box.size.y(), box.size.z()};
  added.primitive_poses.emplace_back();
  return apply(scene);
}

void SceneEditor::removeBox(const std::string & name)
{
  auto scene = makeDifference();
  auto & removed = scene.world.collision_objects.emplace_back();
  removed.header.frame_id = kBaseFrame;
  removed.id = name;
  removed.operation = CollisionObject::REMOVE;
  std::ignore = apply(scene);
}

bool SceneEditor::apply(const PlanningScene & difference)
{
  auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  request->scene = difference;
  const auto response = callService(*m_applyScene, request, *m_clock);
  return response && response->success;
}

}  // namespace justina_manipulation
