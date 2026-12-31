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

#include "justina_bt_nodes/keep_objects_on.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "justina_bt_nodes/detect_objects_action.hpp"
// It reads the port when it is written in the XML.
#include "justina_bt_nodes/gaze_action.hpp"
#include "rclcpp/logging.hpp"

namespace justina_bt_nodes
{

namespace
{

using Detections = std::vector<justina_interfaces::msg::Detection>;

// m: the camera sees the top of a flat object, such as a fork, at the height of the table.
constexpr double kHeightError{0.04};

}  // namespace

Detections objectsOn(
  const Detections & objects, const geometry_msgs::msg::Point & surface, double radius,
  double height)
{
  auto kept = objects;
  std::erase_if(
    kept, [&](const auto & object) {
      const auto center = centerOf(object).point;
      const double above = center.z - surface.z;
      return std::hypot(center.x - surface.x, center.y - surface.y) > radius ||
             above < -kHeightError || above > height;
    });
  return kept;
}

KeepObjectsOn::KeepObjectsOn(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList KeepObjectsOn::providedPorts()
{
  return {
    BT::InputPort<Detections>("objects", "From AddObjects; empty = none"),
    BT::InputPort<geometry_msgs::msg::PointStamped>("surface", "From ResolveLocation"),
    BT::InputPort<double>("radius", 1.0, "m from the surface point, on the floor"),
    BT::InputPort<double>("height", 0.3, "m above it"),
    BT::OutputPort<Detections>("kept", "The ones that are there; it may be the same entry"),
  };
}

BT::NodeStatus KeepObjectsOn::tick()
{
  const auto surface = getInput<geometry_msgs::msg::PointStamped>("surface");
  if (!surface) {
    throw BT::RuntimeError{"KeepObjectsOn: ", surface.error()};
  }
  const auto objects = getInput<Detections>("objects").value_or(Detections{});
  auto kept = objectsOn(
    objects, surface->point, getInput<double>("radius").value_or(1.0),
    getInput<double>("height").value_or(0.3));
  RCLCPP_INFO(
    rclcpp::get_logger("executive"), "%s: %zu of %zu are here", name().c_str(), kept.size(),
    objects.size());
  setOutput("kept", std::move(kept));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
