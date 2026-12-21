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


#include "justina_executive/mission_server.hpp"

#include <exception>
#include <utility>

namespace justina_executive
{

namespace
{

/// The last status stays available to whoever subscribes later.
const rclcpp::QoS kStatusQos = rclcpp::QoS{1}.transient_local();

}  // namespace

MissionServer::MissionServer(
  rclcpp::Node & node, MissionRunner & runner, std::filesystem::path missionsDir)
: m_node{node},
  m_runner{runner},
  m_missionsDir{std::move(missionsDir)},
  m_statusPublisher{node.create_publisher<ExecutiveStatus>("~/status", kStatusQos)},
  m_server{rclcpp_action::create_server<RunMission>(
      &node, "~/run_mission",
      [this](const auto & uuid, auto goal) {return handleGoal(uuid, std::move(goal));},
      [this](auto goal) {return handleCancel(std::move(goal));},
      [this](auto goal) {handleAccepted(std::move(goal));})}
{
  publishStatus(ExecutiveStatus::IDLE, "");
}

void MissionServer::tick()
{
  if (!m_goal) {
    return;
  }
  if (m_goal->is_canceling()) {
    m_runner.halt();
    finish(RunMission::Result::CANCELED, "canceled");
    return;
  }

  BT::NodeStatus status{BT::NodeStatus::RUNNING};
  try {
    status = m_runner.tickOnce();
  } catch (const std::exception & error) {  // a node threw: the mission cannot go on
    m_runner.halt();
    finish(RunMission::Result::FAILED, error.what());
    return;
  }

  if (status == BT::NodeStatus::SUCCESS) {
    finish(RunMission::Result::SUCCEEDED, "");
  } else if (status == BT::NodeStatus::FAILURE) {
    finish(RunMission::Result::FAILED, "the tree failed");
  }
}

bool MissionServer::isRunning() const noexcept
{
  return m_goal != nullptr;
}

rclcpp_action::GoalResponse MissionServer::handleGoal(
  const rclcpp_action::GoalUUID & /*uuid*/, std::shared_ptr<const RunMission::Goal> goal)
{
  if (m_goal) {
    RCLCPP_WARN(
      m_node.get_logger(), "rejected '%s': '%s' is still running", goal->mission.c_str(),
      m_mission.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  const bool isPlainName =
    !goal->mission.empty() && goal->mission.find('/') == std::string::npos;
  if (!isPlainName || !std::filesystem::is_regular_file(missionFile(goal->mission))) {
    RCLCPP_WARN(
      m_node.get_logger(), "rejected '%s': no %s", goal->mission.c_str(),
      missionFile(goal->mission).c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MissionServer::handleCancel(std::shared_ptr<GoalHandle>/*goal*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;  // the next tick halts the tree
}

void MissionServer::handleAccepted(std::shared_ptr<GoalHandle> goal)
{
  m_goal = std::move(goal);
  m_mission = m_goal->get_goal()->mission;
  try {
    m_runner.load(missionFile(m_mission));
  } catch (const std::exception & error) {
    finish(RunMission::Result::FAILED, std::string{"cannot load the tree: "} + error.what());
    return;
  }
  RCLCPP_INFO(m_node.get_logger(), "mission '%s' started", m_mission.c_str());
  publishStatus(ExecutiveStatus::RUNNING, "");
}

void MissionServer::finish(std::uint8_t code, const std::string & message)
{
  auto result = std::make_shared<RunMission::Result>();
  result->code = code;
  result->message = message;

  switch (code) {
    case RunMission::Result::SUCCEEDED:
      m_goal->succeed(result);
      publishStatus(ExecutiveStatus::SUCCEEDED, message);
      RCLCPP_INFO(m_node.get_logger(), "mission '%s' succeeded", m_mission.c_str());
      break;
    case RunMission::Result::CANCELED:
      m_goal->canceled(result);
      publishStatus(ExecutiveStatus::IDLE, message);
      RCLCPP_INFO(m_node.get_logger(), "mission '%s' canceled", m_mission.c_str());
      break;
    default:
      m_goal->abort(result);
      publishStatus(ExecutiveStatus::FAILED, message);
      RCLCPP_ERROR(
        m_node.get_logger(), "mission '%s' failed: %s", m_mission.c_str(), message.c_str());
      break;
  }
  m_goal.reset();
}

void MissionServer::publishStatus(std::uint8_t state, const std::string & message)
{
  ExecutiveStatus status;
  status.header.stamp = m_node.now();
  status.state = state;
  status.mission = m_mission;
  status.message = message;
  m_statusPublisher->publish(status);
}

std::filesystem::path MissionServer::missionFile(std::string_view mission) const
{
  return m_missionsDir / (std::string{mission} + ".xml");
}

}  // namespace justina_executive
