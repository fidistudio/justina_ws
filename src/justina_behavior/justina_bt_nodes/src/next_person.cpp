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

#include "justina_bt_nodes/next_person.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
// These read the ports when they are written in the XML.
#include "justina_bt_nodes/gaze_action.hpp"
#include "justina_bt_nodes/navigate_to_action.hpp"
#include "justina_bt_nodes/perceive_people_action.hpp"
#include "rclcpp/logging.hpp"

namespace justina_bt_nodes
{

namespace
{

using justina_interfaces::msg::Person;
using Point = geometry_msgs::msg::Point;

constexpr std::array<std::pair<std::string_view, std::uint8_t>, 5> kGestures{{
  {"waving", Person::GESTURE_WAVING},
  {"raising_the_left_arm", Person::GESTURE_RAISING_LEFT_ARM},
  {"raising_the_right_arm", Person::GESTURE_RAISING_RIGHT_ARM},
  {"pointing_to_the_left", Person::GESTURE_POINTING_LEFT},
  {"pointing_to_the_right", Person::GESTURE_POINTING_RIGHT},
}};
constexpr std::array<std::pair<std::string_view, std::uint8_t>, 3> kPostures{{
  {"standing", Person::POSTURE_STANDING},
  {"sitting", Person::POSTURE_SITTING},
  {"lying_down", Person::POSTURE_LYING},
}};
constexpr std::string_view kWearing{"wearing_"};
constexpr std::string_view kShirtColor{"shirt_color"};  // attribute of PerceivePeople

constexpr double kSamePerson{0.5};  // m between two sightings of somebody who does not walk

[[nodiscard]] double distanceBetween(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

[[nodiscard]] Fit yesOrNo(bool fits)
{
  return fits ? Fit::Yes : Fit::No;
}

/// The word of a gesture or a posture; empty if there is none, or if it is not known.
template<typename Words>
[[nodiscard]] std::string wordOf(const Words & words, std::uint8_t value)
{
  const auto word = std::ranges::find(words, value, &Words::value_type::second);
  return word == words.end() ? "" : std::string{word->first};
}

}  // namespace

Fit fitOf(const Person & person, std::string_view wanted)
{
  if (wanted.empty()) {
    return Fit::Yes;
  }
  using Entry = std::pair<std::string_view, std::uint8_t>;
  if (const auto gesture = std::ranges::find(kGestures, wanted, &Entry::first);
    gesture != kGestures.end())
  {
    return yesOrNo(person.gesture == gesture->second);
  }
  if (const auto posture = std::ranges::find(kPostures, wanted, &Entry::first);
    posture != kPostures.end())
  {
    return yesOrNo(person.posture == posture->second);
  }
  if (wanted.starts_with(kWearing)) {
    const auto color = wanted.substr(kWearing.size());
    return yesOrNo(
      std::ranges::any_of(
        person.attributes, [color](const auto & attribute) {
          return attribute.key == kShirtColor && attribute.value == color;
        }));
  }
  return person.person_id.empty() ? Fit::Maybe : yesOrNo(person.person_id == wanted);
}

NextPerson::NextPerson(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode{name, config}
{
}

BT::PortsList NextPerson::providedPorts()
{
  return {
    BT::InputPort<std::vector<Person>>("people", "From PerceivePeople, the closest first"),
    BT::InputPort<std::string>("wanted", "", "A description or a name; empty = anybody"),
    BT::InputPort<geometry_msgs::msg::PoseStamped>("near", "Only people close to this pose"),
    BT::InputPort<double>("max_distance", 2.5, "How close to near, in m"),
    BT::BidirectionalPort<std::vector<Point>>("seen", "Where the people taken so far were"),
    BT::OutputPort<int>("count", "How many were taken so far"),
    BT::OutputPort<std::string>("person_id", "For Gaze"),
    BT::OutputPort<geometry_msgs::msg::PointStamped>("position", "Where that person is"),
    BT::OutputPort<std::string>("posture", "standing, sitting, lying_down or empty"),
    BT::OutputPort<std::string>("gesture", "waving, pointing_to_the_left... or empty"),
    BT::OutputPort<bool>("needs_asking", "Only the person can tell the name"),
  };
}

BT::NodeStatus NextPerson::tick()
{
  const auto people = getInput<std::vector<Person>>("people");
  if (!people) {
    throw BT::RuntimeError{"NextPerson: ", people.error()};
  }
  const auto wanted = getInput<std::string>("wanted").value_or("");
  const auto near = getInput<geometry_msgs::msg::PoseStamped>("near");
  const auto maxDistance = getInput<double>("max_distance").value_or(0.0);
  auto seen = getInput<std::vector<Point>>("seen").value_or(std::vector<Point>{});

  const auto next = std::ranges::find_if(
    *people, [&](const Person & person) {
      const auto & position = person.pose.pose.position;
      const auto isSame = [&position](const Point & other) {
        return distanceBetween(position, other) < kSamePerson;
      };
      return fitOf(person, wanted) != Fit::No && std::ranges::none_of(seen, isSame) &&
             (!near || distanceBetween(position, near->pose.position) <= maxDistance);
    });
  if (next == people->end()) {
    return BT::NodeStatus::FAILURE;
  }
  geometry_msgs::msg::PointStamped position;
  position.header = next->pose.header;
  position.point = next->pose.pose.position;
  seen.push_back(position.point);
  RCLCPP_INFO(
    rclcpp::get_logger("executive"), "%s: person %s at (%.2f, %.2f), %zu so far", name().c_str(),
    idOf(*next).c_str(), position.point.x, position.point.y, seen.size());
  setOutput("count", static_cast<int>(seen.size()));
  setOutput("seen", std::move(seen));
  setOutput("person_id", idOf(*next));
  setOutput("position", position);
  setOutput("posture", wordOf(kPostures, next->posture));
  setOutput("gesture", wordOf(kGestures, next->gesture));
  setOutput("needs_asking", fitOf(*next, wanted) == Fit::Maybe);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace justina_bt_nodes
