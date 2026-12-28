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

#ifndef JUSTINA_BT_NODES__GET_SEARCH_PLAN_HPP_
#define JUSTINA_BT_NODES__GET_SEARCH_PLAN_HPP_

#include <string>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "justina_interfaces/srv/search_plan.hpp"

namespace justina_bt_nodes
{

/// Asks the knowledge base (/knowledge/search_plan) where to look for an object.
///
///   <GetSearchPlan object="coke" locations="{places}"/>
///   <LoopString queue="{places}" value="{place}"> ...
///
/// object may also be a category ("drinks"), room limits the search to a room and
/// needs_surface to the places where she can take it. locations are ids, best place
/// first: where it was last seen, and then where it usually is. FAILURE if there is
/// none.
class GetSearchPlan : public BT::RosServiceNode<justina_interfaces::srv::SearchPlan>
{
public:
  GetSearchPlan(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setRequest(Request::SharedPtr & request) override;
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & response) override;
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__GET_SEARCH_PLAN_HPP_
