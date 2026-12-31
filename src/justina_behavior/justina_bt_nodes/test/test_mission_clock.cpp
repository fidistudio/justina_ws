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

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "justina_bt_nodes/mission_clock.hpp"

using BT::NodeStatus;

/// Whether there are 60 s left in a test of one or two minutes that has just started.
[[nodiscard]] NodeStatus hasAMinute(const std::string & minutes)
{
  const auto clock = std::make_shared<rclcpp::Clock>();
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<justina_bt_nodes::StartClock>("StartClock", clock);
  factory.registerNodeType<justina_bt_nodes::HasTime>("HasTime", clock);
  return factory.createTreeFromText(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><Sequence>"
    "<StartClock minutes=\"" + minutes + "\" deadline=\"{@deadline}\"/>"
    "<HasTime deadline=\"{@deadline}\" seconds=\"60\"/>"
    "</Sequence></BehaviorTree></root>").tickWhileRunning();
}

TEST(MissionClock, DoesNotStartWhatDoesNotFit)
{
  EXPECT_EQ(hasAMinute("2"), NodeStatus::SUCCESS);
  EXPECT_EQ(hasAMinute("0.9"), NodeStatus::FAILURE);
}
