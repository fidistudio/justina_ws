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

#include "justina_navigation/camera_guard.hpp"

#include <memory>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace justina_navigation
{

namespace
{

constexpr std::chrono::seconds kCheckPeriod{1};

}  // namespace

CameraGuard::CameraGuard(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode{"camera_guard", options}
{
  declare_parameter("cloud_timeout", 7.0);
}

nav2::CallbackReturn CameraGuard::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  m_cloudTimeout = std::chrono::duration<double>{get_parameter("cloud_timeout").as_double()};
  if (m_cloudTimeout <= kCheckPeriod) {
    RCLCPP_ERROR(get_logger(), "cloud_timeout must be longer than 1 s");
    return nav2::CallbackReturn::FAILURE;
  }

  m_laserOnlyPublisher =
    create_publisher<Bool>("navigation/laser_only", nav2::qos::LatchedPublisherQoS{});
  m_collisionMonitor =
    std::make_shared<rclcpp::AsyncParametersClient>(shared_from_this(), "collision_monitor");
  m_say = create_action_client<Say>("hri/say");
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn CameraGuard::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  m_laserOnlyPublisher->on_activate();
  m_lastCloud = Clock::now();
  // Only the arrival matters: a generic subscription does not deserialize the points.
  m_cloudSubscription = create_generic_subscription(
    "perception/points_filtered", "sensor_msgs/msg/PointCloud2", nav2::qos::SensorDataQoS{1},
    [this](std::shared_ptr<const rclcpp::SerializedMessage>) {m_lastCloud = Clock::now();});
  m_timer = create_wall_timer(kCheckPeriod, [this] {checkCloud();});
  createBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn CameraGuard::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  m_timer.reset();
  m_cloudSubscription.reset();
  m_laserOnlyPublisher->on_deactivate();
  destroyBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn CameraGuard::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  m_say.reset();
  m_collisionMonitor.reset();
  m_laserOnlyPublisher.reset();
  return nav2::CallbackReturn::SUCCESS;
}

void CameraGuard::checkCloud()
{
  const bool isCameraLost = Clock::now() - m_lastCloud > m_cloudTimeout;
  // Without collision_monitor there is nothing to change yet: the next check retries.
  if (isCameraLost == m_isLaserOnly || !m_collisionMonitor->service_is_ready()) {
    return;
  }
  setLaserOnly(isCameraLost);
  if (isCameraLost) {
    RCLCPP_WARN(
      get_logger(), "no cloud for %.0f s: going on slowly with the laser only",
      m_cloudTimeout.count());
    announce();
  } else {
    RCLCPP_INFO(get_logger(), "the cloud is back: braking with the camera again");
  }
}

void CameraGuard::setLaserOnly(bool isLaserOnly)
{
  m_isLaserOnly = isLaserOnly;
  Bool message;
  message.data = isLaserOnly;
  m_laserOnlyPublisher->publish(message);
  m_collisionMonitor->set_parameters({rclcpp::Parameter{"camera.enabled", !isLaserOnly}});
}

void CameraGuard::announce()
{
  if (!m_say->action_server_is_ready()) {
    return;  // the robot goes on in silence when the hri process is not running
  }
  Say::Goal goal;
  goal.template_key = "nav.no_camera";
  m_say->async_send_goal(goal);
}

}  // namespace justina_navigation

RCLCPP_COMPONENTS_REGISTER_NODE(justina_navigation::CameraGuard)
