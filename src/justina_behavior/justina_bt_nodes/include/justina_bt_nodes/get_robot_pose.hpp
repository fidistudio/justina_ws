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

#ifndef JUSTINA_BT_NODES__GET_ROBOT_POSE_HPP_
#define JUSTINA_BT_NODES__GET_ROBOT_POSE_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "tf2_ros/buffer.hpp"

namespace justina_bt_nodes
{

/// Tells where the robot is in the map, for example to come back later.
///
///   <GetRobotPose pose="{start}"/>
///
/// FAILURE if TF does not know it in a second: the robot is not localized.
class GetRobotPose : public BT::StatefulActionNode
{
public:
  GetRobotPose(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<const tf2_ros::Buffer> tf);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::shared_ptr<const tf2_ros::Buffer> m_tf;
  std::chrono::steady_clock::time_point m_deadline;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__GET_ROBOT_POSE_HPP_
