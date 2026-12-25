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

#include "justina_manipulation/named_poses.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string_view>
#include <utility>

namespace justina_manipulation
{

namespace
{

constexpr std::string_view kControllerSuffix{"_controller"};
constexpr auto kArmLeft = "arm_left";
constexpr auto kArmRight = "arm_right";
constexpr auto kTorso = "torso";
constexpr auto kUpperBody = "upper_body";  // the torso and both arms

/// Each group is called as its controller: arm_left_controller, arm_left.
[[nodiscard]] std::string groupOf(std::string controller)
{
  if (controller.ends_with(kControllerSuffix)) {
    controller.resize(controller.size() - kControllerSuffix.size());
  }
  return controller;
}

}  // namespace

NamedPoses::NamedPoses(const std::filesystem::path & file)
{
  try {
    for (const auto & entry : YAML::LoadFile(file.string())) {
      const auto name = entry.first.as<std::string>();
      Pose pose;
      for (const auto & controller : entry.second) {
        const auto group = groupOf(controller.first.as<std::string>());
        if (group == kTorso || group == kArmLeft || group == kArmRight) {
          pose[group] = controller.second.as<JointPositions>();
        }
      }
      if (pose.size() == 2) {
        throw std::runtime_error{
                "pose '" + name + "' must move one of the torso and the arms, or all of them"};
      }
      m_poses[name] = std::move(pose);
    }
  } catch (const YAML::Exception & error) {
    throw std::runtime_error{file.string() + ": " + error.what()};
  }
}

std::optional<JointTarget> NamedPoses::find(const std::string & name, Side side) const
{
  const auto found = m_poses.find(name);
  if (found == m_poses.end()) {
    return std::nullopt;
  }
  const Pose & pose = found->second;

  if (side != Side::Both) {
    const auto arm = pose.find(side == Side::Left ? kArmLeft : kArmRight);
    return arm == pose.end() ? std::nullopt : std::optional{JointTarget{arm->first, arm->second}};
  }
  if (pose.empty()) {
    return std::nullopt;
  }
  if (pose.size() == 1) {
    return JointTarget{pose.begin()->first, pose.begin()->second};
  }
  JointTarget target{.group = kUpperBody, .positions = {}};
  for (const auto & [group, positions] : pose) {
    target.positions.insert(positions.begin(), positions.end());
  }
  return target;
}

}  // namespace justina_manipulation
