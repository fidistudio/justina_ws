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


#ifndef JUSTINA_EXECUTIVE__MISSION_SERVER_HPP_
#define JUSTINA_EXECUTIVE__MISSION_SERVER_HPP_

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

#include "justina_executive/mission_runner.hpp"
#include "justina_interfaces/action/run_mission.hpp"
#include "justina_interfaces/msg/executive_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace justina_executive
{

/// Serves contract 1, ~/run_mission: runs one mission at a time, tick by
/// tick, and reports it on ~/status.
///
/// A mission is a fixed tree, <missions dir>/<mission>.xml. The timer of the
/// ExecutiveNode calls tick(); the action callbacks and the timer share one
/// thread, so nothing here takes a lock.
class MissionServer
{
public:
  MissionServer(rclcpp::Node & node, MissionRunner & runner, std::filesystem::path missionsDir);

  /// Advances the current mission one tick and ends its Goal when it is over.
  void tick();

  /// True from the moment a Goal is accepted until it ends.
  [[nodiscard]] bool isRunning() const noexcept;

private:
  using RunMission = justina_interfaces::action::RunMission;
  using GoalHandle = rclcpp_action::ServerGoalHandle<RunMission>;
  using ExecutiveStatus = justina_interfaces::msg::ExecutiveStatus;

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const RunMission::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(std::shared_ptr<GoalHandle> goal);
  void handleAccepted(std::shared_ptr<GoalHandle> goal);

  /// Ends the current Goal with code (RunMission::Result) and publishes it.
  void finish(std::uint8_t code, const std::string & message);
  void publishStatus(std::uint8_t state, const std::string & message);
  [[nodiscard]] std::filesystem::path missionFile(std::string_view mission) const;

  rclcpp::Node & m_node;
  MissionRunner & m_runner;
  std::filesystem::path m_missionsDir;
  rclcpp::Publisher<ExecutiveStatus>::SharedPtr m_statusPublisher;
  rclcpp_action::Server<RunMission>::SharedPtr m_server;
  std::shared_ptr<GoalHandle> m_goal;
  std::string m_mission;
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__MISSION_SERVER_HPP_
