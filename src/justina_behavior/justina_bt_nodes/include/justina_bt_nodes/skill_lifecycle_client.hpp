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


#ifndef JUSTINA_BT_NODES__SKILL_LIFECYCLE_CLIENT_HPP_
#define JUSTINA_BT_NODES__SKILL_LIFECYCLE_CLIENT_HPP_

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_bt_nodes
{

/// Primary lifecycle states of a Skill, plus Unknown before the first answer.
enum class SkillState { Unknown, Unconfigured, Inactive, Active };

/// What a request to reach a state has achieved so far.
enum class RequestStatus { Pending, Done, Failed };

/// "inactive" or "active", the states a Task may ask for.
[[nodiscard]] std::optional<SkillState> targetStateFromString(std::string_view text);

/// Moves one Skill (a lifecycle node) to a target state without blocking.
///
/// Chains the transitions it needs, for example configure and then activate
/// to go from Unconfigured to Active, or deactivate and then cleanup to go
/// from Active to Unconfigured (cold: the Skill frees its model). Each call
/// to reach() checks the pending service answer without waiting and sends
/// the next request; the answers arrive through the executor of the node
/// that owns this client.
class SkillLifecycleClient
{
public:
  /// lifecycleNode is the fully qualified name of the Skill, e.g. /hri/say.
  SkillLifecycleClient(
    rclcpp::Node & node, const std::string & lifecycleNode, std::chrono::seconds timeout);

  /// Call it on every tick until it returns Done or Failed. Asking for
  /// another target drops the current one. Fails when the target is not
  /// reached within the timeout or a transition is refused.
  [[nodiscard]] RequestStatus reach(SkillState target);

  /// Asks the Skill its state when it is Unknown and reach() is not running.
  /// Never blocks: the answer shows in state() after a later call.
  void refresh();

  /// Last state the Skill reported; Unknown until it answers.
  [[nodiscard]] SkillState state() const noexcept;

  /// The state it is moving to; empty when idle (reached or failed).
  [[nodiscard]] std::optional<SkillState> target() const noexcept;

private:
  using ChangeState = lifecycle_msgs::srv::ChangeState;
  using GetState = lifecycle_msgs::srv::GetState;

  void start(SkillState target);
  [[nodiscard]] RequestStatus advance();
  [[nodiscard]] bool takeAnswer();
  void sendNextRequest();
  RequestStatus fail(std::string_view reason);
  void dropPendingRequests();

  std::string m_name;
  rclcpp::Logger m_logger;
  std::chrono::seconds m_timeout;
  rclcpp::Client<GetState>::SharedPtr m_getStateClient;
  rclcpp::Client<ChangeState>::SharedPtr m_changeStateClient;

  SkillState m_state{SkillState::Unknown};
  std::optional<SkillState> m_target;
  std::chrono::steady_clock::time_point m_deadline;
  std::optional<rclcpp::Client<GetState>::FutureAndRequestId> m_stateRequest;
  std::optional<rclcpp::Client<ChangeState>::FutureAndRequestId> m_transitionRequest;
  SkillState m_stateAfterTransition{SkillState::Unknown};
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__SKILL_LIFECYCLE_CLIENT_HPP_
