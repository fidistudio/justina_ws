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

#include "justina_bt_nodes/add_objects.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include "justina_bt_nodes/detect_objects_action.hpp"
#include "rclcpp/logging.hpp"

namespace justina_bt_nodes
{

namespace
{

using Detections = std::vector<justina_interfaces::msg::Detection>;
using Points = std::vector<geometry_msgs::msg::Point>;

// m between two sightings of an object: at the edge of the image only a part is seen, and
// its center moves.
constexpr double kSameObject{0.12};

struct Pair
{
  double distance;
  std::size_t inSeen;
  std::size_t inView;
};

}  // namespace

void addNewObjects(Points & seen, const Points & view)
{
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i < seen.size(); ++i) {
    for (std::size_t j = 0; j < view.size(); ++j) {
      const double distance = std::hypot(
        seen[i].x - view[j].x, seen[i].y - view[j].y, seen[i].z - view[j].z);
      if (distance < kSameObject) {
        pairs.push_back({distance, i, j});
      }
    }
  }
  std::ranges::sort(pairs, {}, &Pair::distance);

  std::vector<bool> isTaken(seen.size(), false);
  std::vector<bool> isKnown(view.size(), false);
  for (const auto & pair : pairs) {
    if (!isTaken[pair.inSeen] && !isKnown[pair.inView]) {
      isTaken[pair.inSeen] = true;
      isKnown[pair.inView] = true;
    }
  }
  for (std::size_t j = 0; j < view.size(); ++j) {
    if (!isKnown[j]) {
      seen.push_back(view[j]);
    }
  }
}

AddObjects::AddObjects(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList AddObjects::providedPorts()
{
  return {
    BT::InputPort<Detections>("detections", "From DetectObjects"),
    BT::BidirectionalPort<Points>("seen", "Where the objects so far are"),
    BT::OutputPort<int>("count", "How many there are so far"),
    BT::BidirectionalPort<std::vector<std::string>>("object_ids", "The types so far"),
  };
}

BT::NodeStatus AddObjects::tick()
{
  const auto detections = getInput<Detections>("detections");
  if (!detections) {
    throw BT::RuntimeError{"AddObjects: ", detections.error()};
  }
  Points view;
  std::ranges::transform(
    *detections, std::back_inserter(view),
    [](const auto & detection) {return centerOf(detection).point;});
  auto seen = getInput<Points>("seen").value_or(Points{});
  addNewObjects(seen, view);
  RCLCPP_INFO(
    rclcpp::get_logger("executive"), "%s: %zu in this view, %zu so far", name().c_str(),
    view.size(), seen.size());
  auto types = getInput<std::vector<std::string>>("object_ids").value_or(
    std::vector<std::string>{});
  for (const auto & detection : *detections) {
    const auto & type = detection.detection.results.front().hypothesis.class_id;
    if (std::ranges::find(types, type) == types.end()) {
      types.push_back(type);
    }
  }
  setOutput("object_ids", std::move(types));
  setOutput("count", static_cast<int>(seen.size()));
  setOutput("seen", std::move(seen));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
