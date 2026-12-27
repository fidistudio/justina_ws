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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <vector>

#include "justina_perception/points_filter.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;
using justina_interfaces::msg::ManipulationStatus;
using lifecycle_msgs::msg::State;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

/// PointsFilter with a fake camera that sees a wall 1 m away, and a robot whose
/// only link is a box in front of the left half of the image.
class PointsFilterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  PointsFilterTest()
  : m_filter{std::make_shared<justina_perception::PointsFilter>(
        rclcpp::NodeOptions{}.parameter_overrides({{"pixel_step", 1}}))},
    m_robot{std::make_shared<rclcpp::Node>("fake_robot")},
    m_broadcaster{*m_robot},
    m_description{m_robot->create_publisher<std_msgs::msg::String>(
        "robot_description", rclcpp::QoS{1}.transient_local())},
    m_cameraInfo{m_robot->create_publisher<CameraInfo>("camera/color/camera_info", 1)},
    m_images{m_robot->create_publisher<Image>("camera/depth/image_raw", 1)},
    m_manipulation{m_robot->create_publisher<ManipulationStatus>(
        "manipulation/status", rclcpp::QoS{1}.transient_local())},
    m_clouds{m_robot->create_subscription<PointCloud2>(
        "perception/points_filtered", 1,
        [this](PointCloud2::ConstSharedPtr cloud) {m_cloud = std::move(cloud);})}
  {
    geometry_msgs::msg::TransformStamped arm;
    arm.header.frame_id = "camera";
    arm.child_frame_id = "arm";
    arm.transform.translation.x = -1.0;
    arm.transform.translation.z = 1.0;
    m_broadcaster.sendTransform(arm);

    m_timer = m_robot->create_wall_timer(20ms, [this] {publishCamera();});
    m_executor.add_node(m_filter->get_node_base_interface());
    m_executor.add_node(m_robot);
  }

  void publishDescription()
  {
    std_msgs::msg::String description;
    description.data =
      R"(<robot name="test"><link name="arm"><collision>
        <geometry><box size="1.8 4 0.2"/></geometry>
      </collision></link></robot>)";
    m_description->publish(description);
  }

  /// 4x2 pixels of a wall at 1 m; x goes from -1.5 to 1.5 m.
  void publishCamera()
  {
    CameraInfo info;
    info.k = {1.0, 0.0, 1.5, 0.0, 1.0, 0.5, 0.0, 0.0, 1.0};
    m_cameraInfo->publish(info);

    Image image;
    image.header.frame_id = "camera";
    image.header.stamp = m_robot->now();
    image.encoding = "16UC1";
    image.width = 4;
    image.height = 2;
    image.step = 8;
    for (int pixel = 0; pixel < 8; ++pixel) {
      image.data.push_back(1000 & 0xFF);
      image.data.push_back(1000 >> 8);
    }
    m_images->publish(image);
  }

  /// Whether a cloud arrives before the timeout.
  bool receivesCloud(std::chrono::milliseconds timeout)
  {
    m_cloud.reset();
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!m_cloud && std::chrono::steady_clock::now() < deadline) {
      m_executor.spin_some(5ms);
    }
    return m_cloud != nullptr;
  }

  /// Whether one of the next clouds has these points.
  bool receivesCloudOf(unsigned int points)
  {
    for (int cloud = 0; cloud < 50; ++cloud) {
      if (receivesCloud(1s) && m_cloud->width == points) {
        return true;
      }
    }
    return false;
  }

  std::shared_ptr<justina_perception::PointsFilter> m_filter;
  rclcpp::Node::SharedPtr m_robot;
  tf2_ros::StaticTransformBroadcaster m_broadcaster;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_description;
  rclcpp::Publisher<CameraInfo>::SharedPtr m_cameraInfo;
  rclcpp::Publisher<Image>::SharedPtr m_images;
  rclcpp::Publisher<ManipulationStatus>::SharedPtr m_manipulation;
  rclcpp::Subscription<PointCloud2>::SharedPtr m_clouds;
  rclcpp::TimerBase::SharedPtr m_timer;
  PointCloud2::ConstSharedPtr m_cloud;
  rclcpp::executors::SingleThreadedExecutor m_executor;
};

TEST_F(PointsFilterTest, RemovesTheRobotFromTheCloud)
{
  publishDescription();
  ASSERT_EQ(m_filter->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_filter->activate().id(), State::PRIMARY_STATE_ACTIVE);

  ASSERT_TRUE(receivesCloud(5s));
  EXPECT_EQ(m_cloud->header.frame_id, "camera");
  EXPECT_EQ(m_cloud->width, 4U);  // the right half of the 8 pixels
}

TEST_F(PointsFilterTest, RemovesWhatTheRobotHoldsWhileItHoldsIt)
{
  publishDescription();
  // 1.5 m to the right of the arm: it covers 2 of the 4 pixels that the arm does not.
  ManipulationStatus status;
  auto & arm = status.arms.emplace_back();
  arm.holding = "chips";
  arm.holding_pose.header.frame_id = "arm";
  arm.holding_pose.pose.position.x = 1.5;
  arm.holding_size.x = 0.2;
  arm.holding_size.y = 2.0;
  arm.holding_size.z = 0.2;
  m_manipulation->publish(status);
  ASSERT_EQ(m_filter->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_filter->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(receivesCloudOf(2));

  arm.holding.clear();
  m_manipulation->publish(status);
  EXPECT_TRUE(receivesCloudOf(4));
}

TEST_F(PointsFilterTest, PublishesNothingUntilItKnowsTheRobot)
{
  ASSERT_EQ(m_filter->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_filter->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_FALSE(receivesCloud(500ms));

  publishDescription();
  EXPECT_TRUE(receivesCloud(5s));
}

TEST_F(PointsFilterTest, StopsWhenDeactivated)
{
  publishDescription();
  ASSERT_EQ(m_filter->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_filter->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(receivesCloud(5s));

  ASSERT_EQ(m_filter->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  receivesCloud(100ms);  // what was already on its way
  EXPECT_FALSE(receivesCloud(300ms));
}

TEST_F(PointsFilterTest, RejectsInvalidParameters)
{
  m_filter->set_parameter({"pixel_step", 0});
  EXPECT_EQ(m_filter->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}
