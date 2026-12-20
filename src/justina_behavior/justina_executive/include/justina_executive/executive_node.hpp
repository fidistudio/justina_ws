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


#ifndef JUSTINA_EXECUTIVE__EXECUTIVE_NODE_HPP_
#define JUSTINA_EXECUTIVE__EXECUTIVE_NODE_HPP_

#include "justina_bt_nodes/skill_registry.hpp"
#include "justina_executive/mission_runner.hpp"
#include "justina_executive/mission_server.hpp"
#include "rclcpp/rclcpp.hpp"

namespace justina_executive
{

/// Builds the executive: creates its parts, hands each one its
/// dependencies and owns the timer that ticks the tree. No logic of its own.
///
/// Parameters:
///   tick_period_ms        period of the tick (default 50)
///   missions_dir          folder of <mission>.xml (default share/justina_executive/trees/missions)
///   transition_timeout_s  time a Skill has to reach a lifecycle state (default 60)
///   groot_port            Groot2 monitor port, 0 to turn it off (default 1667)
///   skills.<name>         lifecycle node of each Skill, e.g. skills.say: /hri/say
class ExecutiveNode : public rclcpp::Node
{
public:
  explicit ExecutiveNode(const rclcpp::NodeOptions & options);

private:
  justina_bt_nodes::SkillRegistry m_registry;
  MissionRunner m_runner;
  MissionServer m_missionServer;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__EXECUTIVE_NODE_HPP_
