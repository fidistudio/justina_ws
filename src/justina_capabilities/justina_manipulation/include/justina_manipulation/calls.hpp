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

#ifndef JUSTINA_MANIPULATION__CALLS_HPP_
#define JUSTINA_MANIPULATION__CALLS_HPP_

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <tuple>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// Calls that block until the answer comes, so the steps of a Goal read in
// order. Only for the thread of a Goal, never for the one that spins the client.

namespace justina_manipulation
{

/// Asked while waiting; true means that somebody canceled the work.
using ShouldStop = std::function<bool()>;

[[nodiscard]] inline bool neverStop() {return false;}

enum class CallStatus { Done, Stopped, TimedOut, Rejected };

template<class Future>
[[nodiscard]] CallStatus waitFor(
  const Future & future, rclcpp::Clock & clock, std::chrono::duration<double> timeout,
  const ShouldStop & shouldStop = neverStop)
{
  constexpr std::chrono::milliseconds pollPeriod{20};
  const auto deadline = clock.now() + rclcpp::Duration{timeout};
  while (future.wait_for(pollPeriod) != std::future_status::ready) {
    if (shouldStop() || !rclcpp::ok()) {
      return CallStatus::Stopped;
    }
    if (clock.now() >= deadline) {
      return CallStatus::TimedOut;
    }
  }
  return CallStatus::Done;
}

/// nullptr if the service does not answer in time.
template<class ServiceT>
[[nodiscard]] typename ServiceT::Response::SharedPtr callService(
  rclcpp::Client<ServiceT> & client, typename ServiceT::Request::SharedPtr request,
  rclcpp::Clock & clock)
{
  auto call = client.async_send_request(request);
  if (waitFor(call.future, clock, std::chrono::seconds{5}) != CallStatus::Done) {
    client.remove_pending_request(call);
    return nullptr;
  }
  return call.future.get();
}

template<class ActionT>
struct ActionAnswer
{
  CallStatus status;
  typename ActionT::Result::SharedPtr result;  // only when Done
};

/// Sends a Goal and waits for its result. When somebody cancels or the time is
/// over, it cancels the Goal and waits for the server to stop.
template<class ActionT>
[[nodiscard]] ActionAnswer<ActionT> callAction(
  rclcpp_action::Client<ActionT> & client, const typename ActionT::Goal & goal,
  rclcpp::Clock & clock, std::chrono::duration<double> timeout, const ShouldStop & shouldStop)
{
  constexpr std::chrono::seconds acceptTimeout{5};
  constexpr std::chrono::seconds stopTimeout{3};

  // Without the handle there is nothing to cancel, so a stop waits for it.
  auto handleFuture = client.async_send_goal(goal);
  if (waitFor(handleFuture, clock, acceptTimeout) != CallStatus::Done) {
    return {CallStatus::TimedOut, nullptr};
  }
  const auto handle = handleFuture.get();
  if (!handle) {
    return {CallStatus::Rejected, nullptr};
  }
  const auto resultFuture = client.async_get_result(handle);
  const auto status = waitFor(resultFuture, clock, timeout, shouldStop);
  if (status == CallStatus::Done) {
    return {status, resultFuture.get().result};
  }
  try {
    client.async_cancel_goal(handle);
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
    // It has just finished.
  }
  std::ignore = waitFor(resultFuture, clock, stopTimeout);
  return {status, nullptr};
}

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__CALLS_HPP_
