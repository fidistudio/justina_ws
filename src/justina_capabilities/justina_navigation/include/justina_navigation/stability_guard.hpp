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

#ifndef JUSTINA_NAVIGATION__STABILITY_GUARD_HPP_
#define JUSTINA_NAVIGATION__STABILITY_GUARD_HPP_

#include <optional>
#include <string>

#include "justina_interfaces/msg/manipulation_status.hpp"
#include "justina_navigation/speed_limit_policy.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace justina_navigation
{

/// Limits the speed of Nav2 by the real height of the torso, so a Task that
/// forgets to lower it cannot tip the robot over.
///
/// Reads torso_joint from /joint_states and whether a gripper holds an object
/// from /manipulation/status, and publishes /speed_limit, which the Nav2
/// controller_server already obeys. Until the torso height is known it
/// assumes the torso is at the top of the curve.
///
/// It also holds the speed down while /navigation/laser_only is true, because
/// /speed_limit can have only one publisher.
///
/// A Nav2 lifecycle node, so the same lifecycle manager that starts Nav2
/// starts it and watches it through a bond.
class StabilityGuard : public nav2::LifecycleNode
{
public:
  explicit StabilityGuard(const rclcpp::NodeOptions & options);

protected:
  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

private:
  using JointState = sensor_msgs::msg::JointState;
  using ManipulationStatus = justina_interfaces::msg::ManipulationStatus;
  using SpeedLimit = nav2_msgs::msg::SpeedLimit;

  void storeTorsoHeight(const JointState & jointState);
  void storeCarrying(const ManipulationStatus & status);
  void publishSpeedLimit();

  std::string m_torsoJoint;
  double m_publishRateHz{0.0};
  std::optional<SpeedLimitPolicy> m_policy;
  std::optional<double> m_torsoHeight;
  bool m_isCarrying{false};
  double m_laserOnlyPercent{0.0};
  bool m_isLaserOnly{false};

  nav2::Publisher<SpeedLimit>::SharedPtr m_publisher;
  nav2::Subscription<JointState>::SharedPtr m_jointStateSubscription;
  nav2::Subscription<ManipulationStatus>::SharedPtr m_manipulationSubscription;
  nav2::Subscription<std_msgs::msg::Bool>::SharedPtr m_laserOnlySubscription;
  rclcpp::TimerBase::SharedPtr m_timer;
};

}  // namespace justina_navigation

#endif  // JUSTINA_NAVIGATION__STABILITY_GUARD_HPP_
