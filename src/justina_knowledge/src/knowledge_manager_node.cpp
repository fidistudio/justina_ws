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


#include "justina_knowledge/knowledge_manager_node.hpp"

#include <cmath>
#include <exception>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_knowledge
{

namespace
{

geometry_msgs::msg::PoseStamped toPoseStamped(const Pose2D & pose, const std::string & frameId)
{
  geometry_msgs::msg::PoseStamped stamped;
  stamped.header.frame_id = frameId;  // stamp 0: the latest transform
  stamped.pose.position.x = pose.x;
  stamped.pose.position.y = pose.y;
  stamped.pose.orientation.z = std::sin(pose.yaw / 2.0);
  stamped.pose.orientation.w = std::cos(pose.yaw / 2.0);
  return stamped;
}

}  // namespace

KnowledgeManagerNode::KnowledgeManagerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("knowledge", options)
{
  declare_parameter("arena_file", std::string{});
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  const auto file = get_parameter("arena_file").as_string();
  try {
    m_world.emplace(loadArena(file));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "cannot load the arena: %s", error.what());
    return CallbackReturn::FAILURE;
  }
  // Late readers still get the last announcement.
  m_changedPublisher = create_publisher<KnowledgeChanged>(
    "~/changed", rclcpp::QoS{1}.transient_local());
  RCLCPP_INFO(get_logger(), "arena loaded from %s", file.c_str());
  return CallbackReturn::SUCCESS;
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_activate(
  const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);  // activates the publisher
  m_resolveService = create_service<Resolve>(
    "~/resolve", [this](
      const std::shared_ptr<Resolve::Request> request,
      std::shared_ptr<Resolve::Response> response) {onResolve(request, response);});
  m_vocabularyService = create_service<GetVocabulary>(
    "~/get_vocabulary", [this](
      const std::shared_ptr<GetVocabulary::Request> request,
      std::shared_ptr<GetVocabulary::Response> response) {onGetVocabulary(request, response);});

  KnowledgeChanged changed;
  changed.kinds = {"rooms", "locations", "persons", "objects", "drinks"};
  changed.revision = ++m_revision;
  m_changedPublisher->publish(changed);
  return CallbackReturn::SUCCESS;
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  m_resolveService.reset();
  m_vocabularyService.reset();
  return LifecycleNode::on_deactivate(state);
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

void KnowledgeManagerNode::release()
{
  m_resolveService.reset();
  m_vocabularyService.reset();
  m_changedPublisher.reset();
  m_world.reset();
}

void KnowledgeManagerNode::onResolve(
  const std::shared_ptr<Resolve::Request> request,
  std::shared_ptr<Resolve::Response> response) const
{
  response->code = Resolve::Response::NOT_FOUND;
  const auto kind = kindFromString(request->kind);
  if (!kind) {
    RCLCPP_WARN(get_logger(), "resolve: unknown kind '%s'", request->kind.c_str());
    return;
  }
  const auto found = m_world->resolve(*kind, request->spoken);
  if (!found) {
    return;
  }
  response->code = Resolve::Response::OK;
  response->entity_id = found->entityId;
  response->display_name = found->displayName;
  for (const auto & pose : found->navPoses) {
    response->nav_poses.push_back(toPoseStamped(pose, m_world->frameId()));
  }
  response->has_manip_frame = false;  // comes with Manipulation
}

void KnowledgeManagerNode::onGetVocabulary(
  const std::shared_ptr<GetVocabulary::Request> request,
  std::shared_ptr<GetVocabulary::Response> response) const
{
  const auto kind = kindFromString(request->kind);
  if (!kind) {
    RCLCPP_WARN(get_logger(), "get_vocabulary: unknown kind '%s'", request->kind.c_str());
    return;
  }
  for (const auto & entity : m_world->vocabulary(*kind)) {
    justina_interfaces::msg::VocabularyEntry entry;
    entry.id = entity.id;
    entry.display_name = entity.displayName;
    entry.aliases = entity.aliases;
    response->entries.push_back(std::move(entry));
  }
}

}  // namespace justina_knowledge

RCLCPP_COMPONENTS_REGISTER_NODE(justina_knowledge::KnowledgeManagerNode)
