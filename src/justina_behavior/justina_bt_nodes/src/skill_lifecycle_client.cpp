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


#include "justina_bt_nodes/skill_lifecycle_client.hpp"

#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <tuple>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

namespace justina_bt_nodes
{

namespace
{

using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;

struct Step
{
  std::uint8_t transition;
  SkillState result;
};

/// The one transition that brings from closer to to, if there is one.
[[nodiscard]] std::optional<Step> nextStep(SkillState from, SkillState to)
{
  if (from == to) {
    return std::nullopt;
  }
  switch (from) {
    case SkillState::Unconfigured:
      return Step{Transition::TRANSITION_CONFIGURE, SkillState::Inactive};
    case SkillState::Inactive:
      return to == SkillState::Active ?
             Step{Transition::TRANSITION_ACTIVATE, SkillState::Active} :
             Step{Transition::TRANSITION_CLEANUP, SkillState::Unconfigured};
    case SkillState::Active:
      return Step{Transition::TRANSITION_DEACTIVATE, SkillState::Inactive};
    case SkillState::Unknown:
      break;
  }
  return std::nullopt;
}

[[nodiscard]] SkillState fromPrimaryState(std::uint8_t id)
{
  switch (id) {
    case State::PRIMARY_STATE_UNCONFIGURED:
      return SkillState::Unconfigured;
    case State::PRIMARY_STATE_INACTIVE:
      return SkillState::Inactive;
    case State::PRIMARY_STATE_ACTIVE:
      return SkillState::Active;
    default:  // in a transition, or finalized
      return SkillState::Unknown;
  }
}

template<typename FutureT>
[[nodiscard]] bool isReady(const FutureT & future)
{
  return future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
}

}  // namespace

std::optional<SkillState> targetStateFromString(std::string_view text)
{
  if (text == "inactive") {
    return SkillState::Inactive;
  }
  if (text == "active") {
    return SkillState::Active;
  }
  return std::nullopt;
}

SkillLifecycleClient::SkillLifecycleClient(
  rclcpp::Node & node, const std::string & lifecycleNode, std::chrono::seconds timeout)
: m_name{lifecycleNode},
  m_logger{node.get_logger().get_child("skills")},
  m_timeout{timeout},
  m_getStateClient{node.create_client<GetState>(lifecycleNode + "/get_state")},
  m_changeStateClient{node.create_client<ChangeState>(lifecycleNode + "/change_state")}
{
}

RequestStatus SkillLifecycleClient::reach(SkillState target)
{
  if (m_target != target) {
    if (m_state == target) {
      return RequestStatus::Done;
    }
    start(target);
  }
  return advance();
}

void SkillLifecycleClient::refresh()
{
  if (m_target) {
    return;
  }
  if (m_stateRequest) {
    std::ignore = takeAnswer();
    return;
  }
  if (m_state == SkillState::Unknown && m_getStateClient->service_is_ready()) {
    m_stateRequest.emplace(
      m_getStateClient->async_send_request(std::make_shared<GetState::Request>()));
  }
}

SkillState SkillLifecycleClient::state() const noexcept
{
  return m_state;
}

std::optional<SkillState> SkillLifecycleClient::target() const noexcept
{
  return m_target;
}

void SkillLifecycleClient::start(SkillState target)
{
  dropPendingRequests();
  m_target = target;
  m_deadline = std::chrono::steady_clock::now() + m_timeout;
}

RequestStatus SkillLifecycleClient::advance()
{
  if (m_stateRequest || m_transitionRequest) {
    if (!takeAnswer()) {
      return std::chrono::steady_clock::now() > m_deadline ?
             fail("no answer before the timeout") : RequestStatus::Pending;
    }
    if (m_state == m_target) {
      m_target.reset();
      return RequestStatus::Done;
    }
    if (!m_target) {  // takeAnswer() failed it
      return RequestStatus::Failed;
    }
  }

  if (std::chrono::steady_clock::now() > m_deadline) {
    return fail("not reached before the timeout");
  }
  if (!m_getStateClient->service_is_ready() || !m_changeStateClient->service_is_ready()) {
    return RequestStatus::Pending;  // the Skill has not started yet
  }
  if (m_state != SkillState::Unknown && !nextStep(m_state, *m_target)) {
    return fail("no transition leads there");
  }
  sendNextRequest();
  return RequestStatus::Pending;
}

bool SkillLifecycleClient::takeAnswer()
{
  if (m_stateRequest) {
    if (!isReady(m_stateRequest->future)) {
      return false;
    }
    m_state = fromPrimaryState(m_stateRequest->future.get()->current_state.id);
    m_stateRequest.reset();
    return true;
  }

  if (!isReady(m_transitionRequest->future)) {
    return false;
  }
  const bool isSuccess = m_transitionRequest->future.get()->success;
  m_transitionRequest.reset();
  if (isSuccess) {
    m_state = m_stateAfterTransition;
  } else {
    fail("the transition was refused");
  }
  return true;
}

void SkillLifecycleClient::sendNextRequest()
{
  if (m_state == SkillState::Unknown) {
    m_stateRequest.emplace(
      m_getStateClient->async_send_request(std::make_shared<GetState::Request>()));
    return;
  }

  const Step step = *nextStep(m_state, *m_target);
  auto request = std::make_shared<ChangeState::Request>();
  request->transition.id = step.transition;
  m_stateAfterTransition = step.result;
  m_transitionRequest.emplace(m_changeStateClient->async_send_request(std::move(request)));
}

RequestStatus SkillLifecycleClient::fail(std::string_view reason)
{
  RCLCPP_ERROR(
    m_logger, "%s: %.*s", m_name.c_str(), static_cast<int>(reason.size()), reason.data());
  dropPendingRequests();
  m_target.reset();
  m_state = SkillState::Unknown;  // ask again next time
  return RequestStatus::Failed;
}

void SkillLifecycleClient::dropPendingRequests()
{
  if (m_stateRequest) {
    m_getStateClient->remove_pending_request(m_stateRequest->request_id);
    m_stateRequest.reset();
  }
  if (m_transitionRequest) {
    m_changeStateClient->remove_pending_request(m_transitionRequest->request_id);
    m_transitionRequest.reset();
    m_state = SkillState::Unknown;  // the transition may or may not have happened
  }
}

}  // namespace justina_bt_nodes
