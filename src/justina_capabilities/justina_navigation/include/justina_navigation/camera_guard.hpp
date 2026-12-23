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

#ifndef JUSTINA_NAVIGATION__CAMERA_GUARD_HPP_
#define JUSTINA_NAVIGATION__CAMERA_GUARD_HPP_

#include <chrono>

#include "justina_interfaces/action/say.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace justina_navigation
{

/// Lets the robot go on with the laser when the head camera does not come back.
///
/// collision_monitor stops the robot as soon as the cloud is missing. After
/// cloud_timeout this node turns the camera off in collision_monitor, says so,
/// and publishes /navigation/laser_only, which makes stability_guard slow the
/// robot down. The first cloud that arrives undoes all of it.
///
/// It lives in the navigation container and not next to points_filter, which
/// may be what failed.
class CameraGuard : public nav2::LifecycleNode
{
public:
  explicit CameraGuard(const rclcpp::NodeOptions & options);

protected:
  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

private:
  using Bool = std_msgs::msg::Bool;
  using Say = justina_interfaces::action::Say;
  // The rulebook and the referees count real time, also in Gazebo.
  using Clock = std::chrono::steady_clock;

  void checkCloud();
  void setLaserOnly(bool isLaserOnly);
  void announce();

  std::chrono::duration<double> m_cloudTimeout{0.0};
  Clock::time_point m_lastCloud;
  bool m_isLaserOnly{false};

  rclcpp::GenericSubscription::SharedPtr m_cloudSubscription;
  nav2::Publisher<Bool>::SharedPtr m_laserOnlyPublisher;
  rclcpp::AsyncParametersClient::SharedPtr m_collisionMonitor;
  nav2::ActionClient<Say>::SharedPtr m_say;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__CAMERA_GUARD_HPP_
