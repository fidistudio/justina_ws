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

#ifndef JUSTINA_PERCEPTION__POINTS_FILTER_HPP_
#define JUSTINA_PERCEPTION__POINTS_FILTER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "justina_interfaces/msg/manipulation_status.hpp"
#include "justina_perception/robot_body.hpp"
#include "message_filters/subscriber.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/message_filter.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace justina_perception
{

/// Publishes what the head camera sees, without the robot itself, as a small
/// point cloud: /perception/points_filtered, for the Nav2 costmaps.
///
/// It projects the depth image instead of reading the cloud of the camera: the
/// image is 4 times smaller, and best-effort clouds of 5 MB get lost on the way.
///
/// The body comes from /robot_description, one box per link, placed with the
/// TF of the moment of the image, because the head and the arms move. What the
/// grippers hold is one more box each: Nav2 would stop because of it. The floor
/// stays in the cloud: the costmap needs it to clear what is gone.
class PointsFilter : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit PointsFilter(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

private:
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using Image = sensor_msgs::msg::Image;
  using ManipulationStatus = justina_interfaces::msg::ManipulationStatus;
  using PointCloud2 = sensor_msgs::msg::PointCloud2;

  struct HeldBox
  {
    std::string gripper;
    Eigen::Isometry3f boxFromGripper;
    Eigen::AlignedBox3f box;
  };

  void storeBody(const std::string & urdf);
  void storeHeld(const ManipulationStatus & status);
  void waitForBodyTransforms();
  void filter(const Image & image);

  unsigned int m_pixelStep{1};
  double m_bodyPadding{0.0};
  std::vector<LinkBox> m_body;  // empty until the URDF arrives
  std::vector<HeldBox> m_held;
  CameraInfo::ConstSharedPtr m_cameraInfo;

  std::unique_ptr<tf2_ros::Buffer> m_tf;
  std::unique_ptr<tf2_ros::TransformListener> m_tfListener;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_descriptionSubscription;
  rclcpp::Subscription<CameraInfo>::SharedPtr m_cameraInfoSubscription;
  rclcpp::Subscription<ManipulationStatus>::SharedPtr m_manipulationSubscription;
  rclcpp_lifecycle::LifecyclePublisher<PointCloud2>::SharedPtr m_publisher;

  // Only while active. The filter holds each image until its TF arrive.
  std::unique_ptr<message_filters::Subscriber<Image>> m_imageSubscriber;
  std::unique_ptr<tf2_ros::MessageFilter<Image>> m_imageFilter;
};

}  // namespace justina_perception

#endif  // JUSTINA_PERCEPTION__POINTS_FILTER_HPP_
