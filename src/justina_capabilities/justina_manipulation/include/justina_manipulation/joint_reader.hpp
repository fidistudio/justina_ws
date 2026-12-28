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

#ifndef JUSTINA_MANIPULATION__JOINT_READER_HPP_
#define JUSTINA_MANIPULATION__JOINT_READER_HPP_

#include <cmath>
#include <cstddef>
#include <mutex>
#include <optional>
#include <string>

#include "justina_manipulation/named_poses.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace justina_manipulation
{

/// The last position of each joint, and when the arms moved. It can be read from any thread.
class JointReader
{
public:
  explicit JointReader(rclcpp_lifecycle::LifecycleNode & node)
  : m_subscription{node.create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS{}.keep_last(1),
        [this](const sensor_msgs::msg::JointState & state) {store(state);})}
  {
  }

  /// std::nullopt until the joint is heard for the first time.
  [[nodiscard]] std::optional<double> position(const std::string & joint) const
  {
    const std::scoped_lock lock{m_mutex};
    const auto found = m_positions.find(joint);
    return found == m_positions.end() ? std::nullopt : std::optional{found->second};
  }

  /// Whether no joint of the arms has moved in the last `time` of joint states: if they
  /// arrive late, it does not take silence for stillness. A joint without velocity
  /// counts as still.
  [[nodiscard]] bool areArmsStill(const rclcpp::Duration & time) const
  {
    const std::scoped_lock lock{m_mutex};
    return !m_lastMotion || m_lastStamp - *m_lastMotion >= time;
  }

private:
  static constexpr double kStillSpeed{0.05};  // rad/s

  void store(const sensor_msgs::msg::JointState & state)
  {
    const std::scoped_lock lock{m_mutex};
    m_lastStamp = state.header.stamp;
    for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i) {
      m_positions[state.name[i]] = state.position[i];
    }
    for (std::size_t i = 0; i < state.name.size() && i < state.velocity.size(); ++i) {
      if (state.name[i].starts_with("arm_") && std::abs(state.velocity[i]) > kStillSpeed) {
        m_lastMotion = m_lastStamp;
      }
    }
  }

  mutable std::mutex m_mutex;
  JointPositions m_positions;
  rclcpp::Time m_lastStamp;
  std::optional<rclcpp::Time> m_lastMotion;  // of the arms
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr m_subscription;
};

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__JOINT_READER_HPP_
