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


#include "justina_executive/startup_gate.hpp"

#include <future>
#include <memory>

namespace justina_executive
{

namespace
{

constexpr std::chrono::seconds kRetryPeriod{1};

}  // namespace

StartupGate::StartupGate(
  rclcpp::Node & node, const std::string & service, std::chrono::seconds timeout)
: m_logger{node.get_logger()},
  m_deadline{std::chrono::steady_clock::now() + timeout}
{
  if (service.empty()) {
    m_isOpen = true;
  } else {
    m_client = node.create_client<Trigger>(service);
  }
}

bool StartupGate::isOpen()
{
  if (m_isOpen) {
    return true;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now > m_deadline) {
    open("no answer before the timeout");
    return true;
  }

  if (m_request) {
    if (m_request->future.wait_for(std::chrono::seconds{0}) != std::future_status::ready) {
      return false;
    }
    const bool isReady = m_request->future.get()->success;
    m_request.reset();
    if (isReady) {
      open("ready");
      return true;
    }
  }
  if (now >= m_nextRequest && m_client->service_is_ready()) {
    m_request.emplace(m_client->async_send_request(std::make_shared<Trigger::Request>()));
    m_nextRequest = now + kRetryPeriod;
  }
  return false;
}

void StartupGate::open(const char * reason)
{
  RCLCPP_INFO(
    m_logger, "%s: %s; applying the Skills' profile", m_client->get_service_name(), reason);
  if (m_request) {
    m_client->remove_pending_request(m_request->request_id);
    m_request.reset();
  }
  m_isOpen = true;
}

}  // namespace justina_executive
