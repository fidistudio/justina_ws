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

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <string>
#include <utility>
#include <vector>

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

// A frame per pose: the first one keeps the bare name, the rest get _2, _3...
void addFrames(
  const std::string & prefix, const Entity & entity, const std::vector<Pose2D> & poses,
  const std::string & frameId, std::vector<geometry_msgs::msg::TransformStamped> & frames)
{
  for (std::size_t index = 0; index < poses.size(); ++index) {
    const auto pose = toPoseStamped(poses[index], frameId);
    geometry_msgs::msg::TransformStamped frame;
    frame.header.frame_id = frameId;
    frame.child_frame_id = prefix + entity.id + (index == 0 ? "" : "_" + std::to_string(index + 1));
    frame.transform.translation.x = pose.pose.position.x;
    frame.transform.translation.y = pose.pose.position.y;
    frame.transform.rotation = pose.pose.orientation;
    frames.push_back(std::move(frame));
  }
}

using SightingMsg = justina_interfaces::msg::ObjectSighting;

std::optional<Ownership> toOwnership(std::uint8_t ownership)
{
  switch (ownership) {
    case SightingMsg::OWNERSHIP_UNKNOWN:
      return Ownership::Unknown;
    case SightingMsg::OWNERSHIP_AT_LOCATION:
      return Ownership::AtLocation;
    case SightingMsg::OWNERSHIP_HELD_BY_PERSON:
      return Ownership::HeldByPerson;
    case SightingMsg::OWNERSHIP_HELD_BY_ROBOT:
      return Ownership::HeldByRobot;
    default:
      return std::nullopt;
  }
}

std::uint8_t toMsg(Ownership ownership)
{
  switch (ownership) {
    case Ownership::AtLocation:
      return SightingMsg::OWNERSHIP_AT_LOCATION;
    case Ownership::HeldByPerson:
      return SightingMsg::OWNERSHIP_HELD_BY_PERSON;
    case Ownership::HeldByRobot:
      return SightingMsg::OWNERSHIP_HELD_BY_ROBOT;
    case Ownership::Unknown:
      break;
  }
  return SightingMsg::OWNERSHIP_UNKNOWN;
}

}  // namespace

KnowledgeManagerNode::KnowledgeManagerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("knowledge", options)
{
  declare_parameter("arena_file", std::string{});
  declare_parameter("publish_tf", false);
  declare_parameter("min_face_score", 0.4);
  declare_parameter("min_rename_score", 0.5);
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
  m_people.emplace(
    static_cast<float>(get_parameter("min_face_score").as_double()),
    static_cast<float>(get_parameter("min_rename_score").as_double()));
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
  m_world->forgetObjects();  // a new attempt: somebody may have moved them
  m_resolveService = create_service<Resolve>(
    "~/resolve", [this](
      const std::shared_ptr<Resolve::Request> request,
      std::shared_ptr<Resolve::Response> response) {onResolve(request, response);});
  m_vocabularyService = create_service<GetVocabulary>(
    "~/get_vocabulary", [this](
      const std::shared_ptr<GetVocabulary::Request> request,
      std::shared_ptr<GetVocabulary::Response> response) {onGetVocabulary(request, response);});
  m_searchPlanService = create_service<SearchPlan>(
    "~/search_plan", [this](
      const std::shared_ptr<SearchPlan::Request> request,
      std::shared_ptr<SearchPlan::Response> response) {onSearchPlan(request, response);});
  m_updateObjectService = create_service<UpdateObject>(
    "~/update_object", [this](
      const std::shared_ptr<UpdateObject::Request> request,
      std::shared_ptr<UpdateObject::Response> response) {onUpdateObject(request, response);});
  m_compareObjectsService = create_service<CompareObjects>(
    "~/compare_objects", [this](
      const std::shared_ptr<CompareObjects::Request> request,
      std::shared_ptr<CompareObjects::Response> response) {onCompareObjects(request, response);});
  m_getDestinationService = create_service<GetDestination>(
    "~/get_destination", [this](
      const std::shared_ptr<GetDestination::Request> request,
      std::shared_ptr<GetDestination::Response> response) {onGetDestination(request, response);});
  m_queryObjectsService = create_service<QueryObjects>(
    "~/query_objects", [this](
      const std::shared_ptr<QueryObjects::Request> request,
      std::shared_ptr<QueryObjects::Response> response) {onQueryObjects(request, response);});
  m_rememberService = create_service<RememberPerson>(
    "~/remember_person", [this](
      const std::shared_ptr<RememberPerson::Request> request,
      std::shared_ptr<RememberPerson::Response> response) {onRememberPerson(request, response);});
  m_matchService = create_service<MatchPerson>(
    "~/match_person", [this](
      const std::shared_ptr<MatchPerson::Request> request,
      std::shared_ptr<MatchPerson::Response> response) {onMatchPerson(request, response);});
  m_forgetService = create_service<Trigger>(
    "~/forget_people", [this](
      const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> response) {onForgetPeople(*response);});

  KnowledgeChanged changed;
  changed.kinds = {"rooms", "locations", "persons", "guests", "objects", "drinks"};
  changed.revision = ++m_revision;
  m_changedPublisher->publish(changed);

  if (get_parameter("publish_tf").as_bool()) {
    publishPlaces();
  }
  return CallbackReturn::SUCCESS;
}

void KnowledgeManagerNode::publishPlaces()
{
  // The places never move while the node is active, so they go once to
  // /tf_static (latched) and cost nothing after that.
  std::vector<geometry_msgs::msg::TransformStamped> frames;
  const auto & frameId = m_world->frameId();
  for (const auto & entity : m_world->vocabulary(Kind::Locations)) {
    addFrames("nav/", entity, m_world->resolve(Kind::Locations, entity.id)->navPoses, frameId,
      frames);
  }
  for (const auto & entity : m_world->vocabulary(Kind::Rooms)) {
    addFrames("room/", entity, m_world->resolve(Kind::Rooms, entity.id)->navPoses, frameId, frames);
  }
  const auto stamp = now();
  for (auto & frame : frames) {
    frame.header.stamp = stamp;
  }
  m_placesBroadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
  m_placesBroadcaster->sendTransform(frames);
  RCLCPP_INFO(get_logger(), "%zu places on /tf_static", frames.size());
}

KnowledgeManagerNode::CallbackReturn KnowledgeManagerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  closeServices();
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

void KnowledgeManagerNode::closeServices()
{
  m_placesBroadcaster.reset();
  m_resolveService.reset();
  m_vocabularyService.reset();
  m_searchPlanService.reset();
  m_updateObjectService.reset();
  m_queryObjectsService.reset();
  m_compareObjectsService.reset();
  m_getDestinationService.reset();
  m_rememberService.reset();
  m_matchService.reset();
  m_forgetService.reset();
}

void KnowledgeManagerNode::release()
{
  closeServices();
  m_changedPublisher.reset();
  m_people.reset();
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
  response->shelf_ids = found->shelfIds;
  response->location_class = found->locationClass;
  for (const auto & pose : found->navPoses) {
    response->nav_poses.push_back(toPoseStamped(pose, m_world->frameId()));
  }
  if (found->surface) {
    response->has_manip_frame = true;
    const Pose2D under{found->surface->x, found->surface->y};
    response->manip_frame = toPoseStamped(under, m_world->frameId());
    response->manip_frame.pose.position.z = found->surface->z;
  }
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
    entry.category = entity.categoryId;
    response->entries.push_back(std::move(entry));
  }
}

void KnowledgeManagerNode::onSearchPlan(
  const std::shared_ptr<SearchPlan::Request> request,
  std::shared_ptr<SearchPlan::Response> response) const
{
  const auto places = m_world->searchPlan(
    request->object_or_category, request->room, request->needs_surface);
  if (!places || places->empty()) {
    response->code = SearchPlan::Response::NOT_FOUND;
    return;
  }
  response->code = SearchPlan::Response::OK;
  response->location_ids = *places;
}

void KnowledgeManagerNode::onUpdateObject(
  const std::shared_ptr<UpdateObject::Request> request,
  std::shared_ptr<UpdateObject::Response> response)
{
  const auto & sighting = request->sighting;
  const auto ownership = toOwnership(sighting.ownership);
  if (!ownership) {
    response->code = UpdateObject::Response::INVALID;
    response->message = "no such ownership";
    return;
  }
  const std::chrono::nanoseconds stamp{now().nanoseconds()};
  switch (m_world->updateObject({sighting.type_id, *ownership, sighting.owner_id, stamp})) {
    case UpdateResult::Ok:
      response->code = UpdateObject::Response::OK;
      RCLCPP_INFO(
        get_logger(), "%s: %s '%s'", sighting.type_id.c_str(),
        *ownership == Ownership::Unknown ? "not at" : "now with", sighting.owner_id.c_str());
      break;
    case UpdateResult::UnknownObject:
      response->code = UpdateObject::Response::UNKNOWN_TYPE;
      response->message = "unknown object '" + sighting.type_id + "'";
      break;
    case UpdateResult::UnknownLocation:
      response->code = UpdateObject::Response::UNKNOWN_LOCATION;
      response->message = "unknown location '" + sighting.owner_id + "'";
      break;
  }
}

void KnowledgeManagerNode::onQueryObjects(
  const std::shared_ptr<QueryObjects::Request> request,
  std::shared_ptr<QueryObjects::Response> response) const
{
  if (!request->attribute.empty()) {
    RCLCPP_WARN(get_logger(), "query_objects: the attributes are not kept yet");
    return;
  }
  for (const auto & seen : m_world->sightings(request->category, request->location_id)) {
    auto & sighting = response->sightings.emplace_back();
    sighting.type_id = seen.typeId;
    sighting.ownership = toMsg(seen.ownership);
    sighting.owner_id = seen.ownerId;
    sighting.stamp = rclcpp::Time{seen.stamp.count()};
  }
}

void KnowledgeManagerNode::onGetDestination(
  const std::shared_ptr<GetDestination::Request> request,
  std::shared_ptr<GetDestination::Response> response) const
{
  const auto object = m_world->resolve(Kind::Objects, request->object);
  const auto destination = m_world->destinationOf(request->object);
  if (object) {
    response->object_name = object->displayName;
  }
  if (!destination) {
    RCLCPP_WARN(get_logger(), "get_destination: no place for '%s'", request->object.c_str());
    response->code = GetDestination::Response::NOT_FOUND;
    return;
  }
  response->code = GetDestination::Response::OK;
  response->location_id = destination->place.entityId;
  response->within_reach_id = destination->withinReachId;
  response->location_name = destination->place.displayName;
  response->similar_name = destination->similarName;
}

void KnowledgeManagerNode::onCompareObjects(
  const std::shared_ptr<CompareObjects::Request> request,
  std::shared_ptr<CompareObjects::Response> response) const
{
  const auto object = m_world->compareObjects(request->type_ids, request->comparison);
  if (!object) {
    RCLCPP_WARN(
      get_logger(), "compare_objects: no size_cm or weight_g to tell the %s",
      request->comparison.c_str());
    response->code = CompareObjects::Response::UNKNOWN;
    return;
  }
  response->code = CompareObjects::Response::OK;
  response->type_id = object->entityId;
  response->display_name = object->displayName;
}

void KnowledgeManagerNode::onRememberPerson(
  const std::shared_ptr<RememberPerson::Request> request,
  std::shared_ptr<RememberPerson::Response> response)
{
  // An alias of a name of the arena is that name, so "alex" and "Alex" are one.
  const auto known = m_world->resolve(Kind::Persons, request->name);
  const auto id = known ? known->entityId : request->name;
  const auto result = m_people->remember(
    {id, request->role, request->favorite_drink, request->description, request->face_embedding});
  switch (result) {
    case RememberResult::Invalid:
      RCLCPP_WARN(get_logger(), "remember_person: it takes a name and a face");
      response->code = RememberPerson::Response::INVALID;
      return;
    case RememberResult::NameTaken:
      RCLCPP_WARN(get_logger(), "somebody else is already called %s", id.c_str());
      response->code = RememberPerson::Response::NAME_TAKEN;
      return;
    case RememberResult::Renamed:
      RCLCPP_INFO(get_logger(), "I knew that face: now it is %s", id.c_str());
      break;
    case RememberResult::Updated:
      RCLCPP_INFO(get_logger(), "I already knew %s: face updated", id.c_str());
      break;
    case RememberResult::Added:
      RCLCPP_INFO(get_logger(), "I will remember %s", id.c_str());
      break;
  }
  response->code = RememberPerson::Response::OK;
  response->person_id = id;
}

void KnowledgeManagerNode::onMatchPerson(
  const std::shared_ptr<MatchPerson::Request> request,
  std::shared_ptr<MatchPerson::Response> response) const
{
  response->code = MatchPerson::Response::NOT_FOUND;
  if (const auto match = m_people->match(request->face_embedding)) {
    response->code = MatchPerson::Response::OK;
    response->person_id = match->id;
    response->score = match->score;
  }
}

void KnowledgeManagerNode::onForgetPeople(Trigger::Response & response)
{
  response.success = true;
  response.message = std::to_string(m_people->clear()) + " people forgotten";
  RCLCPP_INFO(get_logger(), "%s", response.message.c_str());
}

}  // namespace justina_knowledge

RCLCPP_COMPONENTS_REGISTER_NODE(justina_knowledge::KnowledgeManagerNode)
