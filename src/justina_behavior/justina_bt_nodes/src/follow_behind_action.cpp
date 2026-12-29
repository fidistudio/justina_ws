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

#include "justina_bt_nodes/follow_behind_action.hpp"

#include <memory>
#include <string>

namespace justina_bt_nodes
{

using justina_interfaces::action::FollowPerson;

FollowBehindAction::FollowBehindAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: DrainedActionNode<FollowPerson>(name, config, params)
{
}

BT::PortsList FollowBehindAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::string>("person_id", "", "From PerceivePeople; empty = the closest one"),
      BT::InputPort<float>("follow_distance", 0.0F, "Metres to the person; 0 = its default"),
      BT::OutputPort<std::string>("following", "Who it follows now, for Gaze"),
      BT::OutputPort<bool>("is_in_sight", "false while it looks for the person"),
  });
}

bool FollowBehindAction::setGoal(Goal & goal)
{
  goal.person_id = getInput<std::string>("person_id").value_or("");
  goal.follow_distance = getInput<float>("follow_distance").value_or(0.0F);
  return true;
}

BT::NodeStatus FollowBehindAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
{
  setOutput("following", feedback->person_id);
  setOutput("is_in_sight", feedback->state == Feedback::TRACKING);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FollowBehindAction::onResultReceived(const WrappedResult & result)
{
  RCLCPP_INFO(logger(), "%s: FollowPerson answered code %u", name().c_str(), result.result->code);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus FollowBehindAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
