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
#include "justina_interfaces/srv/get_vocabulary.hpp"
#include "justina_interfaces/srv/resolve.hpp"
#include "justina_knowledge/world_state_service.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace justina_knowledge
{

/// The knowledge base as a lifecycle node (/knowledge). Configure reads the
/// arena file; activate opens the services and announces the data on
/// /knowledge/changed so readers drop their caches.
///
///   ros2 service call /knowledge/resolve justina_interfaces/srv/Resolve
///     "{kind: location, spoken: fridge}"   (one line)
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
  using Resolve = justina_interfaces::srv::Resolve;
  using GetVocabulary = justina_interfaces::srv::GetVocabulary;
  using KnowledgeChanged = justina_interfaces::msg::KnowledgeChanged;

  void onResolve(
    const std::shared_ptr<Resolve::Request> request, std::shared_ptr<Resolve::Response> response)
  const;
  void onGetVocabulary(
    const std::shared_ptr<GetVocabulary::Request> request,
    std::shared_ptr<GetVocabulary::Response> response) const;
  void release();

  std::optional<WorldStateService> m_world;
  std::uint64_t m_revision{0};
  rclcpp_lifecycle::LifecyclePublisher<KnowledgeChanged>::SharedPtr m_changedPublisher;
  rclcpp::Service<Resolve>::SharedPtr m_resolveService;
  rclcpp::Service<GetVocabulary>::SharedPtr m_vocabularyService;
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__KNOWLEDGE_MANAGER_NODE_HPP_
