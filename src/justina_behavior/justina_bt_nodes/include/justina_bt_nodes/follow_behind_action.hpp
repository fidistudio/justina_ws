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

#ifndef JUSTINA_BT_NODES__FOLLOW_BEHIND_ACTION_HPP_
#define JUSTINA_BT_NODES__FOLLOW_BEHIND_ACTION_HPP_

#include <memory>
#include <string>

#include "justina_bt_nodes/drained_action_node.hpp"
#include "justina_interfaces/action/follow_person.hpp"

namespace justina_bt_nodes
{

/// Drives behind a person with the FollowPerson Skill (/navigation/follow_person).
///
///   <FollowBehind person_id="{person}" following="{following}" is_in_sight="{is_in_sight}"/>
///   <Gaze mode="track_person" person_id="{following}"/>
///
/// It never ends well: something else in the tree has to stop it when they arrive.
/// FAILURE is that the person is lost. perceive_people must be active and the head
/// must look at the person; following is who to look at, because the number of a track
/// changes after losing sight.
///
/// The Skill is part of navigation, so it is not prepared on demand (see NavigateTo).
class FollowBehindAction : public DrainedActionNode<justina_interfaces::action::FollowPerson>
{
public:
  FollowBehindAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setGoal(Goal & goal) override;
  BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__FOLLOW_BEHIND_ACTION_HPP_
