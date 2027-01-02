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


#include "justina_bt_nodes/register_nodes.hpp"

#include <functional>
#include <memory>

#include "behaviortree_cpp/decorators/loop_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "justina_bt_nodes/add_objects.hpp"
#include "justina_bt_nodes/adjust_base_action.hpp"
#include "justina_bt_nodes/announce.hpp"
#include "justina_bt_nodes/ask_image_action.hpp"
#include "justina_bt_nodes/back_up_action.hpp"
#include "justina_bt_nodes/choose_object.hpp"
#include "justina_bt_nodes/detect_objects_action.hpp"
#include "justina_bt_nodes/detect_sound_action.hpp"
#include "justina_bt_nodes/face_object.hpp"
#include "justina_bt_nodes/face_point.hpp"
#include "justina_bt_nodes/follow_behind_action.hpp"
#include "justina_bt_nodes/forget_people.hpp"
#include "justina_bt_nodes/gaze_action.hpp"
#include "justina_bt_nodes/get_destination.hpp"
#include "justina_bt_nodes/get_robot_pose.hpp"
#include "justina_bt_nodes/get_search_plan.hpp"
#include "justina_bt_nodes/handover_action.hpp"
#include "justina_bt_nodes/has_word.hpp"
#include "justina_bt_nodes/interpret_action.hpp"
#include "justina_bt_nodes/is_holding.hpp"
#include "justina_bt_nodes/is_near.hpp"
#include "justina_bt_nodes/keep_objects_on.hpp"
#include "justina_bt_nodes/listen_action.hpp"
#include "justina_bt_nodes/mission_clock.hpp"
#include "justina_bt_nodes/move_to_named_pose_action.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"
#include "justina_bt_nodes/next_person.hpp"
#include "justina_bt_nodes/perceive_people_action.hpp"
#include "justina_bt_nodes/perceive_placement_action.hpp"
#include "justina_bt_nodes/pick_action.hpp"
#include "justina_bt_nodes/place_action.hpp"
#include "justina_bt_nodes/prepare_skill.hpp"
#include "justina_bt_nodes/read_object.hpp"
#include "justina_bt_nodes/release_skill.hpp"
#include "justina_bt_nodes/remember_person.hpp"
#include "justina_bt_nodes/resolve_location.hpp"
#include "justina_bt_nodes/say_action.hpp"
#include "justina_bt_nodes/update_object.hpp"
#include "justina_bt_nodes/wait_for_call.hpp"
#include "justina_bt_nodes/wait_for_door.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace justina_bt_nodes
{

namespace
{

/// One buffer for every GetRobotPose; the listener fills it while the node spins.
struct Tf
{
  explicit Tf(rclcpp::Node & node)
  : buffer{node.get_clock()},
    listener{buffer, tf2_ros::TransformListener::RequiredInterfaces{node}, false}
  {
  }

  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
};

}  // namespace

void registerNodes(
  BT::BehaviorTreeFactory & factory, const std::shared_ptr<rclcpp::Node> & node,
  SkillRegistry & registry)
{
  // The factory copies its extra arguments into every node it builds, so the
  // registry goes through std::ref. RosNodeParams names the default action;
  // a tree can change it with the action_name port.
  factory.registerNodeType<AddObjects>("AddObjects");
  factory.registerNodeType<FaceObject>("FaceObject");
  factory.registerNodeType<FacePoint>("FacePoint");
  factory.registerNodeType<HasWord>("HasWord");
  factory.registerNodeType<IsNear>("IsNear");
  factory.registerNodeType<KeepObjectsOn>("KeepObjectsOn");
  factory.registerNodeType<BT::LoopNode<justina_interfaces::msg::Detection>>("LoopObjects");
  factory.registerNodeType<ReadObject>("ReadObject");
  factory.registerNodeType<StartClock>("StartClock", node->get_clock());
  factory.registerNodeType<HasTime>("HasTime", node->get_clock());
  factory.registerNodeType<NextPerson>("NextPerson");
  const auto tf = std::make_shared<Tf>(*node);
  factory.registerNodeType<GetRobotPose>(
    "GetRobotPose", std::shared_ptr<const tf2_ros::Buffer>{tf, &tf->buffer});
  factory.registerNodeType<WaitForCall>("WaitForCall", BT::RosNodeParams{node, "/hri/attention"});
  factory.registerNodeType<WaitForDoor>("WaitForDoor", BT::RosNodeParams{node, "/base/scan"});
  factory.registerNodeType<PrepareSkill>("PrepareSkill", std::ref(registry));
  factory.registerNodeType<ReleaseSkill>("ReleaseSkill", std::ref(registry));
  factory.registerNodeType<SayAction>(
    "Say", BT::RosNodeParams{node, "/hri/say"}, std::ref(registry));
  factory.registerNodeType<Announce>(
    "Announce", rclcpp_action::create_client<justina_interfaces::action::Say>(node, "/hri/say"),
    std::ref(registry));
  factory.registerNodeType<DetectSoundAction>(
    "DetectSound", BT::RosNodeParams{node, "/hri/detect_sound"}, std::ref(registry));
  factory.registerNodeType<ListenAction>(
    "Listen", BT::RosNodeParams{node, "/hri/listen"}, std::ref(registry));
  factory.registerNodeType<InterpretAction>(
    "Interpret", BT::RosNodeParams{node, "/reasoning/interpret"}, std::ref(registry));
  factory.registerNodeType<AskImageAction>(
    "AskImage", BT::RosNodeParams{node, "/reasoning/ask_image"}, std::ref(registry));
  factory.registerNodeType<GazeAction>(
    "Gaze", BT::RosNodeParams{node, "/gaze"}, std::ref(registry));
  factory.registerNodeType<DetectObjectsAction>(
    "DetectObjects", BT::RosNodeParams{node, "/perception/detect_objects"}, std::ref(registry));
  factory.registerNodeType<PerceivePeopleAction>(
    "PerceivePeople", BT::RosNodeParams{node, "/perception/perceive_people"}, std::ref(registry));
  factory.registerNodeType<PerceivePlacementAction>(
    "PerceivePlacement", BT::RosNodeParams{node, "/perception/perceive_placement"},
    std::ref(registry));
  factory.registerNodeType<MoveToNamedPoseAction>(
    "MoveToNamedPose", BT::RosNodeParams{node, "/manipulation/move_to_named_pose"},
    std::ref(registry));
  factory.registerNodeType<PickAction>(
    "Pick", BT::RosNodeParams{node, "/manipulation/pick"}, std::ref(registry));
  factory.registerNodeType<IsHolding>(
    "IsHolding", BT::RosNodeParams{node, "/manipulation/status"});
  factory.registerNodeType<HandoverAction>(
    "Handover", BT::RosNodeParams{node, "/manipulation/handover"}, std::ref(registry));
  factory.registerNodeType<PlaceAction>(
    "Place", BT::RosNodeParams{node, "/manipulation/place"}, std::ref(registry));
  factory.registerNodeType<NavigateToAction>(
    "NavigateTo", BT::RosNodeParams{node, "/navigate_to_pose"});
  factory.registerNodeType<FollowBehindAction>(
    "FollowBehind", BT::RosNodeParams{node, "/navigation/follow_person"});
  factory.registerNodeType<AdjustBaseAction>(
    "AdjustBase", BT::RosNodeParams{node, "/adjust_base"});
  factory.registerNodeType<BackUpAction>("BackUp", BT::RosNodeParams{node, "/backup"});
  factory.registerNodeType<ResolveLocation>(
    "ResolveLocation", BT::RosNodeParams{node, "/knowledge/resolve"});
  factory.registerNodeType<ChooseObject>(
    "ChooseObject", BT::RosNodeParams{node, "/knowledge/compare_objects"});
  factory.registerNodeType<GetDestination>(
    "GetDestination", BT::RosNodeParams{node, "/knowledge/get_destination"});
  factory.registerNodeType<GetSearchPlan>(
    "GetSearchPlan", BT::RosNodeParams{node, "/knowledge/search_plan"});
  factory.registerNodeType<UpdateObject>(
    "UpdateObject", BT::RosNodeParams{node, "/knowledge/update_object"});
  factory.registerNodeType<RememberPerson>(
    "RememberPerson", BT::RosNodeParams{node, "/knowledge/remember_person"});
  factory.registerNodeType<ForgetPeople>(
    "ForgetPeople", BT::RosNodeParams{node, "/knowledge/forget_people"});
}

}  // namespace justina_bt_nodes
