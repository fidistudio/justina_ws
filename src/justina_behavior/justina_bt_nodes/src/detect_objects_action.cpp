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

#include "justina_bt_nodes/detect_objects_action.hpp"

#include <cstdint>
#include <string>
#include <vector>

#include "justina_bt_nodes/keep_objects_on.hpp"
// It reads the port surface when it is written in the XML.
#include "justina_bt_nodes/gaze_action.hpp"

namespace justina_bt_nodes
{

namespace
{

using DetectObjects = justina_interfaces::action::DetectObjects;
using Detections = std::vector<justina_interfaces::msg::Detection>;

// m around the point of a surface. From 3 m away the camera errs some centimetres, also down.
constexpr double kRadius{1.0};
constexpr double kHeight{0.4};
constexpr double kBelow{0.1};

}  // namespace

geometry_msgs::msg::PointStamped centerOf(const justina_interfaces::msg::Detection & detection)
{
  geometry_msgs::msg::PointStamped center;
  center.header = detection.detection.header;
  center.point = detection.detection.bbox.center.position;
  return center;
}

DetectObjectsAction::DetectObjectsAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params,
  SkillRegistry & registry)
: SkillActionNode<DetectObjects>(name, config, params, registry, std::string{kSkill})
{
}

BT::PortsList DetectObjectsAction::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<std::vector<std::string>>(
        "queries", std::vector<std::string>{},
        "Ids, names or categories, such as coke;snacks; empty = every object"),
      BT::InputPort<geometry_msgs::msg::PointStamped>(
        "surface", "Only what is on that furniture; without it, everything in sight"),
      BT::InputPort<bool>("want_attributes", false, "Also tell the color"),
      BT::InputPort<std::uint16_t>("max_results", 0, "Only the best ones; 0 = all"),
      BT::OutputPort<Detections>("detections", "Every object found, best first"),
      BT::OutputPort<Detections::value_type>("object", "The best one, for Pick"),
      BT::OutputPort<geometry_msgs::msg::PointStamped>("position", "Center of the best one"),
      BT::OutputPort<std::string>("object_id", "Knowledge id of the best one"),
      BT::OutputPort<int>("count", "How many were found"),
      BT::OutputPort<std::uint8_t>("code", "DetectObjects result code: 0 OK, 1 NOT_FOUND"),
  });
}

bool DetectObjectsAction::setGoal(Goal & goal)
{
  goal.mode = Goal::ONCE;
  goal.queries = getInput<std::vector<std::string>>("queries").value_or(goal.queries);
  goal.want_attributes = getInput<bool>("want_attributes").value_or(false);
  goal.max_results = getInput<std::uint16_t>("max_results").value_or(0);
  return true;
}

BT::NodeStatus DetectObjectsAction::onResultReceived(const WrappedResult & result)
{
  auto [code, detections] = *result.result;
  const auto seen = detections.size();
  if (const auto surface = getInput<geometry_msgs::msg::PointStamped>("surface")) {
    auto bottom = surface->point;
    bottom.z -= kBelow;
    detections = objectsOn(detections, bottom, kRadius, kHeight);
  }
  if (detections.empty() && seen > 0) {
    RCLCPP_INFO(logger(), "%s: the %zu it sees are on other furniture", name().c_str(), seen);
    code = DetectObjects::Result::NOT_FOUND;
  }
  setOutput("code", code);
  setOutput("count", static_cast<int>(detections.size()));
  setOutput("detections", detections);
  if (detections.empty()) {
    RCLCPP_INFO(logger(), "%s: nothing found, code %u", name().c_str(), code);
    return BT::NodeStatus::FAILURE;
  }
  const auto & best = detections.front();
  setOutput("object", best);
  setOutput("position", centerOf(best));
  setOutput("object_id", best.detection.results.front().hypothesis.class_id);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus DetectObjectsAction::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
  return BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
