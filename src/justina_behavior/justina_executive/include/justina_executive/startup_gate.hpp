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

#ifndef JUSTINA_EXECUTIVE__STARTUP_GATE_HPP_
#define JUSTINA_EXECUTIVE__STARTUP_GATE_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace justina_executive
{

/// Opens once a Trigger service answers success, for example Nav2's
/// /lifecycle_manager_navigation/is_active, or once the timeout passes, so
/// that the executive also runs without that service. An empty service name
/// opens it right away. Never blocks: call isOpen() on every tick.
///
/// The executive loads the hot and warm Skills only after it opens: loading
/// models while Nav2 starts left some of its Actions undiscovered.
class StartupGate
{
public:
  StartupGate(rclcpp::Node & node, const std::string & service, std::chrono::seconds timeout);

  [[nodiscard]] bool isOpen();

private:
  using Trigger = std_srvs::srv::Trigger;

  void open(const char * reason);

  rclcpp::Logger m_logger;
  rclcpp::Client<Trigger>::SharedPtr m_client;
  std::chrono::steady_clock::time_point m_deadline;
  std::chrono::steady_clock::time_point m_nextRequest;
  std::optional<rclcpp::Client<Trigger>::FutureAndRequestId> m_request;
  bool m_isOpen{false};
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__STARTUP_GATE_HPP_
