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

#ifndef JUSTINA_MANIPULATION__HAND_WATCHER_HPP_
#define JUSTINA_MANIPULATION__HAND_WATCHER_HPP_

#include <Eigen/Geometry>

#include <atomic>
#include <cstddef>
#include <memory>

#include "justina_manipulation/named_poses.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"

namespace justina_manipulation
{

/// Tells whether a bag hangs from a hand, with the points of the head camera: the grippers
/// do not feel what they touch, and the handle of a bag is too thin for them to notice when
/// they close. It listens to the camera only while it exists.
class HandWatcher
{
public:
  /// The buffer belongs to the caller and outlives it.
  HandWatcher(rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, Side side);

  /// In the last cloud. False until the first one.
  [[nodiscard]] bool seesBag() const {return *m_seesBag;}

private:
  // Shared with the callback, which may still be running when this is destroyed.
  std::shared_ptr<std::atomic<bool>> m_seesBag{std::make_shared<std::atomic<bool>>(false)};
  rclcpp::CallbackGroup::SharedPtr m_callbackGroup;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_subscription;
};

/// How many points of the cloud are where a bag would hang. `fromCloud` takes them to the
/// hand, with the axes of kBaseFrame.
[[nodiscard]] std::size_t countPointsUnderHand(
  const sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Isometry3d & fromCloud);

}  // namespace justina_manipulation

#endif  // JUSTINA_MANIPULATION__HAND_WATCHER_HPP_
