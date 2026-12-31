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


#ifndef JUSTINA_KNOWLEDGE__KNOWLEDGE_MANAGER_NODE_HPP_
#define JUSTINA_KNOWLEDGE__KNOWLEDGE_MANAGER_NODE_HPP_

#include <cstdint>
#include <memory>
#include <optional>

#include "justina_interfaces/msg/knowledge_changed.hpp"
#include "justina_interfaces/srv/compare_objects.hpp"
#include "justina_interfaces/srv/get_destination.hpp"
#include "justina_interfaces/srv/get_vocabulary.hpp"
#include "justina_interfaces/srv/match_person.hpp"
#include "justina_interfaces/srv/query_objects.hpp"
#include "justina_interfaces/srv/remember_person.hpp"
#include "justina_interfaces/srv/resolve.hpp"
#include "justina_interfaces/srv/search_plan.hpp"
#include "justina_interfaces/srv/update_object.hpp"
#include "justina_knowledge/person_registry.hpp"
#include "justina_knowledge/world_state_service.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

namespace justina_knowledge
{

/// The knowledge base as a lifecycle node (/knowledge). Configure reads the
/// arena file; activate opens the services and announces the data on
/// /knowledge/changed so readers drop their caches. With publish_tf it also
/// puts every place on /tf_static (nav/<location>, room/<room>), so RViz shows
/// where the robot will stand.
///
///   ros2 service call /knowledge/resolve justina_interfaces/srv/Resolve
///     "{kind: location, spoken: fridge}"   (one line)
///
/// It also keeps the people the robot meets (remember_person, match_person),
/// only in memory: ~/forget_people and cleanup forget them. And where the objects
/// were last seen (update_object, query_objects): activate forgets it.
class KnowledgeManagerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit KnowledgeManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  using CompareObjects = justina_interfaces::srv::CompareObjects;
  using GetDestination = justina_interfaces::srv::GetDestination;
  using Resolve = justina_interfaces::srv::Resolve;
  using GetVocabulary = justina_interfaces::srv::GetVocabulary;
  using SearchPlan = justina_interfaces::srv::SearchPlan;
  using UpdateObject = justina_interfaces::srv::UpdateObject;
  using QueryObjects = justina_interfaces::srv::QueryObjects;
  using RememberPerson = justina_interfaces::srv::RememberPerson;
  using MatchPerson = justina_interfaces::srv::MatchPerson;
  using Trigger = std_srvs::srv::Trigger;
  using KnowledgeChanged = justina_interfaces::msg::KnowledgeChanged;

  void onResolve(
    const std::shared_ptr<Resolve::Request> request, std::shared_ptr<Resolve::Response> response)
  const;
  void onGetVocabulary(
    const std::shared_ptr<GetVocabulary::Request> request,
    std::shared_ptr<GetVocabulary::Response> response) const;
  void onSearchPlan(
    const std::shared_ptr<SearchPlan::Request> request,
    std::shared_ptr<SearchPlan::Response> response) const;
  void onUpdateObject(
    const std::shared_ptr<UpdateObject::Request> request,
    std::shared_ptr<UpdateObject::Response> response);
  void onQueryObjects(
    const std::shared_ptr<QueryObjects::Request> request,
    std::shared_ptr<QueryObjects::Response> response) const;
  void onGetDestination(
    const std::shared_ptr<GetDestination::Request> request,
    std::shared_ptr<GetDestination::Response> response) const;
  void onCompareObjects(
    const std::shared_ptr<CompareObjects::Request> request,
    std::shared_ptr<CompareObjects::Response> response) const;
  void onRememberPerson(
    const std::shared_ptr<RememberPerson::Request> request,
    std::shared_ptr<RememberPerson::Response> response);
  void onMatchPerson(
    const std::shared_ptr<MatchPerson::Request> request,
    std::shared_ptr<MatchPerson::Response> response) const;
  void onForgetPeople(Trigger::Response & response);
  void publishPlaces();
  void closeServices();
  void release();

  std::optional<WorldStateService> m_world;
  std::optional<PersonRegistry> m_people;
  std::uint64_t m_revision{0};
  rclcpp_lifecycle::LifecyclePublisher<KnowledgeChanged>::SharedPtr m_changedPublisher;
  rclcpp::Service<Resolve>::SharedPtr m_resolveService;
  rclcpp::Service<GetVocabulary>::SharedPtr m_vocabularyService;
  rclcpp::Service<SearchPlan>::SharedPtr m_searchPlanService;
  rclcpp::Service<UpdateObject>::SharedPtr m_updateObjectService;
  rclcpp::Service<QueryObjects>::SharedPtr m_queryObjectsService;
  rclcpp::Service<CompareObjects>::SharedPtr m_compareObjectsService;
  rclcpp::Service<GetDestination>::SharedPtr m_getDestinationService;
  rclcpp::Service<RememberPerson>::SharedPtr m_rememberService;
  rclcpp::Service<MatchPerson>::SharedPtr m_matchService;
  rclcpp::Service<Trigger>::SharedPtr m_forgetService;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> m_placesBroadcaster;
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__KNOWLEDGE_MANAGER_NODE_HPP_
