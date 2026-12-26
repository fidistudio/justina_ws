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

#include "justina_perception/points_filter.hpp"

#include <exception>
#include <stdexcept>
#include <utility>

#include "justina_perception/depth_projection.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/create_timer_ros.hpp"

namespace justina_perception
{

namespace
{

constexpr int kWarnPeriodMs{5000};
// Images waiting for their TF, which arrive a few milliseconds later.
constexpr unsigned int kImageQueue{5};

}  // namespace

PointsFilter::PointsFilter(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode{"points_filter", options}
{
  declare_parameter("pixel_step", 4);
  declare_parameter("body_padding", 0.05);
}

PointsFilter::CallbackReturn PointsFilter::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  const auto pixelStep = get_parameter("pixel_step").as_int();
  m_bodyPadding = get_parameter("body_padding").as_double();
  if (pixelStep < 1 || m_bodyPadding < 0.0) {
    RCLCPP_ERROR(get_logger(), "pixel_step must be at least 1 and body_padding not negative");
    return CallbackReturn::FAILURE;
  }
  m_pixelStep = static_cast<unsigned int>(pixelStep);

  m_tf = std::make_unique<tf2_ros::Buffer>(get_clock());
  m_tf->setCreateTimerInterface(
    std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  // Without its own thread: this node's executor feeds the buffer.
  m_tfListener = std::make_unique<tf2_ros::TransformListener>(
    *m_tf, tf2_ros::TransformListener::RequiredInterfaces{*this}, false);

  m_publisher = create_publisher<PointCloud2>("perception/points_filtered", 1);
  m_descriptionSubscription = create_subscription<std_msgs::msg::String>(
    "robot_description", rclcpp::QoS{1}.transient_local(),
    [this](const std_msgs::msg::String & description) {storeBody(description.data);});
  m_cameraInfoSubscription = create_subscription<CameraInfo>(
    "camera/color/camera_info", rclcpp::SensorDataQoS{}.keep_last(1),
    [this](CameraInfo::ConstSharedPtr cameraInfo) {m_cameraInfo = std::move(cameraInfo);});
  m_manipulationSubscription = create_subscription<ManipulationStatus>(
    "manipulation/status", rclcpp::QoS{1}.transient_local(),
    [this](const ManipulationStatus & status) {storeHeld(status);});
  return CallbackReturn::SUCCESS;
}

PointsFilter::CallbackReturn PointsFilter::on_activate(const rclcpp_lifecycle::State & state)
{
  m_imageSubscriber = std::make_unique<message_filters::Subscriber<Image>>(
    *this, "camera/depth/image_raw", rclcpp::SensorDataQoS{}.keep_last(1));
  m_imageFilter = std::make_unique<tf2_ros::MessageFilter<Image>>(
    *m_imageSubscriber, *m_tf, "", kImageQueue, get_node_logging_interface(),
    get_node_clock_interface());
  m_imageFilter->registerCallback(
    [this](const Image::ConstSharedPtr & image) {filter(*image);});
  waitForBodyTransforms();
  return LifecycleNode::on_activate(state);
}

PointsFilter::CallbackReturn PointsFilter::on_deactivate(const rclcpp_lifecycle::State & state)
{
  m_imageFilter.reset();
  m_imageSubscriber.reset();
  return LifecycleNode::on_deactivate(state);
}

PointsFilter::CallbackReturn PointsFilter::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  m_manipulationSubscription.reset();
  m_cameraInfoSubscription.reset();
  m_descriptionSubscription.reset();
  m_publisher.reset();
  m_tfListener.reset();
  m_tf.reset();
  m_cameraInfo.reset();
  m_body.clear();
  m_held.clear();
  return CallbackReturn::SUCCESS;
}

void PointsFilter::storeBody(const std::string & urdf)
{
  try {
    m_body = makeLinkBoxes(urdf, m_bodyPadding);
  } catch (const std::runtime_error & error) {
    RCLCPP_ERROR(get_logger(), "invalid robot_description: %s", error.what());
    return;
  }
  RCLCPP_INFO(get_logger(), "filtering %zu links of the robot", m_body.size());
  waitForBodyTransforms();
}

void PointsFilter::storeHeld(const ManipulationStatus & status)
{
  m_held.clear();
  for (const auto & arm : status.arms) {
    if (arm.holding.empty()) {
      continue;
    }
    Eigen::Isometry3d gripperFromBox;
    Eigen::Vector3d size;
    tf2::fromMsg(arm.holding_pose.pose, gripperFromBox);
    tf2::fromMsg(arm.holding_size, size);
    // The padding also covers what it tilts in the hand on the way.
    const Eigen::Vector3d corner = 0.5 * size + Eigen::Vector3d::Constant(m_bodyPadding);
    m_held.push_back(
      {arm.holding_pose.header.frame_id, gripperFromBox.inverse().cast<float>(),
        Eigen::AlignedBox3d{-corner, corner}.cast<float>()});
  }
}

void PointsFilter::waitForBodyTransforms()
{
  if (!m_imageFilter) {
    return;
  }
  std::vector<std::string> links;
  links.reserve(m_body.size());
  for (const auto & [link, box] : m_body) {
    links.push_back(link);
  }
  m_imageFilter->setTargetFrames(links);
}

void PointsFilter::filter(const Image & image)
{
  if (m_body.empty() || !m_cameraInfo) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarnPeriodMs, "no cloud yet: waiting for %s",
      m_body.empty() ? "robot_description" : "camera_info");
    return;
  }
  try {
    std::vector<PlacedBox> boxes;
    boxes.reserve(m_body.size() + m_held.size());
    const auto fromCamera = [&](const std::string & frame) -> Eigen::Isometry3f {
        const auto transform = m_tf->lookupTransform(
          frame, image.header.frame_id, tf2_ros::fromMsg(image.header.stamp));
        return tf2::transformToEigen(transform).cast<float>();
      };
    for (const auto & [link, box] : m_body) {
      boxes.push_back({fromCamera(link), box});
    }
    for (const auto & [gripper, boxFromGripper, box] : m_held) {
      boxes.push_back({boxFromGripper * fromCamera(gripper), box});
    }
    m_publisher->publish(projectDepth(image, *m_cameraInfo, m_pixelStep, boxes));
  } catch (const std::exception & error) {  // TF, or an image it cannot read
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarnPeriodMs, "image dropped: %s", error.what());
  }
}

}  // namespace justina_perception

RCLCPP_COMPONENTS_REGISTER_NODE(justina_perception::PointsFilter)
