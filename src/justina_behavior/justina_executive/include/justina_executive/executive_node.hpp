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
#include "justina_executive/startup_gate.hpp"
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
///   skills.<name>.node    lifecycle node of each Skill, e.g. /hri/say
///   skills.<name>.vram_mb VRAM its model takes while loaded (default 0)
///   vram_budget_mb        VRAM the loaded Skills may take together (default 7000)
///   profile               which profiles.<profile> to apply (default "default")
///   profiles.<profile>.<name>  hot, warm or cold: what the Skill keeps loaded
///                         while no Task needs it (default cold)
///
///   apply_profile_after   Trigger service that must answer success before the
///                         hot and warm Skills load; empty: right away
///                         (default /lifecycle_manager_navigation/is_active)
///   apply_profile_timeout_s  load them anyway after this long (default 120)
///
/// While no mission runs, every tick also takes each Skill to the state its
/// keep asks for, once apply_profile_after allows it.
class ExecutiveNode : public rclcpp::Node
{
public:
  explicit ExecutiveNode(const rclcpp::NodeOptions & options);

private:
  justina_bt_nodes::SkillRegistry m_registry;
  MissionRunner m_runner;
  MissionServer m_missionServer;
  StartupGate m_startupGate;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_executive

#endif  // JUSTINA_EXECUTIVE__EXECUTIVE_NODE_HPP_
