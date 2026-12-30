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

#include "justina_manipulation/hand_watcher.hpp"

#include "rclcpp/logging.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace justina_manipulation
{

namespace
{

// Where the bag hangs, in metres from the hand. The first 12 cm under it are missing in the
// cloud, which leaves out the body of the robot with a margin.
const Eigen::AlignedBox3f kUnderHand{
  Eigen::Vector3f{-0.12F, -0.15F, -0.40F}, Eigen::Vector3f{0.12F, 0.15F, -0.12F}};
constexpr std::size_t kMinPoints{80};  // a bag of 20 x 20 cm has more than 1000

}  // namespace

std::size_t countPointsUnderHand(
  const sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Isometry3d & fromCloud)
{
  const Eigen::Isometry3f transform = fromCloud.cast<float>();
  std::size_t count{0};
  for (sensor_msgs::PointCloud2ConstIterator<float> point{cloud, "x"}; point != point.end();
    ++point)
  {
    if (kUnderHand.contains(transform * Eigen::Vector3f{point[0], point[1], point[2]})) {
      ++count;
    }
  }
  return count;
}

HandWatcher::HandWatcher(
  rclcpp_lifecycle::LifecycleNode & node, const tf2_ros::Buffer & tf, Side side)
: m_callbackGroup{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)}
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = m_callbackGroup;
  m_subscription = node.create_subscription<sensor_msgs::msg::PointCloud2>(
    "perception/points_filtered", rclcpp::SensorDataQoS{}.keep_last(1),
    [&tf, side, logger = node.get_logger(), seesBag = m_seesBag](
      const sensor_msgs::msg::PointCloud2 & cloud) {
      try {
        const auto baseFrom = [&tf](const std::string & frame) {
          return tf2::transformToEigen(tf.lookupTransform(kBaseFrame, frame, tf2::TimePointZero));
        };
        auto fromCloud = baseFrom(cloud.header.frame_id);
        fromCloud.pretranslate(-baseFrom(graspingFrame(side)).translation());
        *seesBag = countPointsUnderHand(cloud, fromCloud) >= kMinPoints;
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN(logger, "%s", error.what());
      }
    }, options);
}

}  // namespace justina_manipulation
