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

#ifndef JUSTINA_BT_NODES__MISSION_CLOCK_HPP_
#define JUSTINA_BT_NODES__MISSION_CLOCK_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/clock.hpp"

namespace justina_bt_nodes
{

/// Starts the time of a test, such as the 7 minutes of Pick and Place.
///
///   <StartClock minutes="7" deadline="{@deadline}"/>
///
/// deadline is when it ends, in seconds of the clock of the node: the simulated one in
/// Gazebo.
class StartClock : public BT::SyncActionNode
{
public:
  StartClock(
    const std::string & name, const BT::NodeConfig & config, rclcpp::Clock::SharedPtr clock);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  rclcpp::Clock::SharedPtr m_clock;
};

/// Whether there is time left for something, so that she does not start what she cannot
/// finish.
///
///   <HasTime deadline="{@deadline}" seconds="40"/>
class HasTime : public BT::ConditionNode
{
public:
  HasTime(
    const std::string & name, const BT::NodeConfig & config, rclcpp::Clock::SharedPtr clock);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  rclcpp::Clock::SharedPtr m_clock;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__MISSION_CLOCK_HPP_
