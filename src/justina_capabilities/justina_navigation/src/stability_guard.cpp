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

#include "justina_navigation/stability_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_navigation
{

namespace
{

// Higher than any torso height, so an unknown height takes the slowest speed.
constexpr double kUnknownTorsoHeight{std::numeric_limits<double>::infinity()};

}  // namespace

StabilityGuard::StabilityGuard(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode{"stability_guard", options}
{
  declare_parameter("torso_joint", "torso_joint");
  declare_parameter("torso_height_points", std::vector<double>{0.0, 0.15, 0.30});
  declare_parameter("speed_percent_points", std::vector<double>{100.0, 60.0, 35.0});
  declare_parameter("carrying_object_percent", 70.0);
  declare_parameter("laser_only_percent", 35.0);
  declare_parameter("publish_rate_hz", 10.0);
}

nav2::CallbackReturn StabilityGuard::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  m_torsoJoint = get_parameter("torso_joint").as_string();
  m_publishRateHz = get_parameter("publish_rate_hz").as_double();
  if (m_publishRateHz <= 0.0) {
    RCLCPP_ERROR(get_logger(), "publish_rate_hz must be positive");
    return nav2::CallbackReturn::FAILURE;
  }
  m_laserOnlyPercent = get_parameter("laser_only_percent").as_double();
  if (m_laserOnlyPercent <= 0.0 || m_laserOnlyPercent > 100.0) {
    RCLCPP_ERROR(get_logger(), "laser_only_percent must be in (0, 100]");
    return nav2::CallbackReturn::FAILURE;
  }

  try {
    m_policy.emplace(
      get_parameter("torso_height_points").as_double_array(),
      get_parameter("speed_percent_points").as_double_array(),
      get_parameter("carrying_object_percent").as_double());
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Invalid parameters: %s", error.what());
    return nav2::CallbackReturn::FAILURE;
  }

  m_publisher = create_publisher<SpeedLimit>("speed_limit");
  // Only the latest joint state matters, so a short best-effort queue is enough.
  m_jointStateSubscription = create_subscription<JointState>(
    "joint_states",
    [this](const JointState & jointState) {storeTorsoHeight(jointState);},
    nav2::qos::SensorDataQoS{1});
  m_manipulationSubscription = create_subscription<ManipulationStatus>(
    "manipulation/status",
    [this](const ManipulationStatus & status) {storeCarrying(status);},
    nav2::qos::LatchedSubscriptionQoS{1});
  m_laserOnlySubscription = create_subscription<std_msgs::msg::Bool>(
    "navigation/laser_only",
    [this](const std_msgs::msg::Bool & laserOnly) {m_isLaserOnly = laserOnly.data;},
    nav2::qos::LatchedSubscriptionQoS{1});

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn StabilityGuard::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  m_publisher->on_activate();
  const std::chrono::duration<double> period{1.0 / m_publishRateHz};
  m_timer = create_timer(period, [this] {publishSpeedLimit();});
  createBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn StabilityGuard::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  m_timer.reset();
  m_publisher->on_deactivate();
  destroyBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn StabilityGuard::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  m_jointStateSubscription.reset();
  m_manipulationSubscription.reset();
  m_laserOnlySubscription.reset();
  m_publisher.reset();
  m_policy.reset();
  m_torsoHeight.reset();
  m_isCarrying = false;
  m_isLaserOnly = false;
  return nav2::CallbackReturn::SUCCESS;
}

void StabilityGuard::storeTorsoHeight(const JointState & jointState)
{
  const auto joint = std::ranges::find(jointState.name, m_torsoJoint);
  const auto index = static_cast<std::size_t>(std::distance(jointState.name.begin(), joint));
  if (joint != jointState.name.end() && index < jointState.position.size()) {
    m_torsoHeight = jointState.position[index];
  }
}

void StabilityGuard::storeCarrying(const ManipulationStatus & status)
{
  m_isCarrying = std::ranges::any_of(
    status.arms, [](const auto & arm) {return !arm.holding.empty();});
}

void StabilityGuard::publishSpeedLimit()
{
  SpeedLimit limit;
  limit.header.stamp = now();
  limit.percentage = true;
  limit.speed_limit =
    m_policy->speedPercent(m_torsoHeight.value_or(kUnknownTorsoHeight), m_isCarrying);
  if (m_isLaserOnly) {
    limit.speed_limit = std::min(limit.speed_limit, m_laserOnlyPercent);
  }
  m_publisher->publish(limit);
}

}  // namespace justina_navigation

RCLCPP_COMPONENTS_REGISTER_NODE(justina_navigation::StabilityGuard)
