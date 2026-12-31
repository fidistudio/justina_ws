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

// m between two sightings of an object: at the edge of the image only a part is seen, and
// its center moves.
constexpr double kSameObject{0.12};

struct Pair
{
  double distance;
  std::size_t inSeen;
  std::size_t inView;
};

/// What the detector thinks that an object is.
[[nodiscard]] const auto & bestOf(const justina_interfaces::msg::Detection & object)
{
  return object.detection.results.front().hypothesis;
}

}  // namespace

void addNewObjects(Detections & seen, const Detections & view)
{
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i < seen.size(); ++i) {
    const auto before = centerOf(seen[i]).point;
    for (std::size_t j = 0; j < view.size(); ++j) {
      const auto now = centerOf(view[j]).point;
      const double distance = std::hypot(before.x - now.x, before.y - now.y, before.z - now.z);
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
      if (bestOf(view[pair.inView]).score > bestOf(seen[pair.inSeen]).score) {
        seen[pair.inSeen] = view[pair.inView];
      }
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
    BT::BidirectionalPort<Detections>("seen", "The objects so far"),
    BT::OutputPort<int>("count", "How many there are so far"),
    BT::OutputPort<std::vector<std::string>>("object_ids", "The types so far"),
  };
}

BT::NodeStatus AddObjects::tick()
{
  const auto detections = getInput<Detections>("detections");
  if (!detections) {
    throw BT::RuntimeError{"AddObjects: ", detections.error()};
  }
  auto seen = getInput<Detections>("seen").value_or(Detections{});
  addNewObjects(seen, *detections);
  RCLCPP_INFO(
    rclcpp::get_logger("executive"), "%s: %zu in this view, %zu so far", name().c_str(),
    detections->size(), seen.size());
  std::vector<std::string> types;
  for (const auto & object : seen) {
    const auto & type = bestOf(object).class_id;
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
