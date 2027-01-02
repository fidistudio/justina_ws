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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

#include "justina_navigation/adjust_base.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_ros_common/tf2_factories.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using action_msgs::msg::GoalStatus;
using action_msgs::msg::GoalStatusArray;
using Action = justina_interfaces::action::AdjustBase;
using justina_navigation::AdjustBase;

namespace
{

constexpr double kResolution{0.05};
constexpr int kCells{60};
constexpr double kRadius{0.27};
constexpr double kPeriod{0.02};  // s

}  // namespace

/// AdjustBase in its node, with a robot that does what it is told, in an empty room.
class AdjustBaseTest : public testing::Test
{
protected:
  void SetUp() override
  {
    m_node->declare_parameter("cycle_frequency", 20.0);
    m_node->declare_parameter("local_frame", "odom");
    m_node->declare_parameter("global_frame", "odom");
    m_node->declare_parameter("robot_base_frame", "base_footprint");
    m_node->declare_parameter("transform_tolerance", 0.5);
    m_tf->setUsingDedicatedThread(true);  // this test fills it
    moveRobot();

    m_checker = std::make_shared<nav2_costmap_2d::CostmapTopicCollisionChecker>(
      m_costmapSubscriber, m_footprintSubscriber, "test");
    m_behavior.configure(m_node, "adjust_base", m_tf, m_checker, nullptr);
    m_node->configure();
    m_node->activate();
    m_behavior.activate();
    m_costmapPublisher->on_activate();
    m_footprintPublisher->on_activate();
    m_executor.add_node(m_node->get_node_base_interface());
    m_executor.add_node(m_world);

    m_costmap.header.frame_id = "odom";
    m_costmap.metadata.resolution = kResolution;
    m_costmap.metadata.size_x = m_costmap.metadata.size_y = kCells;
    m_costmap.metadata.origin.position.x = -0.5 * kCells * kResolution;
    m_costmap.metadata.origin.position.y = -0.5 * kCells * kResolution;
    m_costmap.data.assign(kCells * kCells, 0);
  }

  void TearDown() override
  {
    m_behavior.deactivate();
    m_behavior.cleanup();
  }

  /// A wall across the room, x metres ahead.
  void addWall(double x)
  {
    const int column = static_cast<int>(x / kResolution) + kCells / 2;
    for (int row = 0; row < kCells; ++row) {
      m_costmap.data[row * kCells + column] = 254;
    }
  }

  void sayNavigation(int status)
  {
    GoalStatusArray goals;
    goals.status_list.emplace_back().status = static_cast<std::int8_t>(status);
    m_navigation->publish(goals);
  }

  /// Sends the target, as a displacement, and lets the robot move until there is a result.
  std::uint16_t run(
    double x, double y, double yaw = 0.0, const std::function<void(double)> & onTime = {})
  {
    spin(300ms);
    Action::Goal goal;
    goal.target.header.frame_id = "base_footprint";
    goal.target.pose.position.x = x;
    goal.target.pose.position.y = y;
    goal.target.pose.orientation.z = std::sin(0.5 * yaw);
    goal.target.pose.orientation.w = std::cos(0.5 * yaw);
    EXPECT_TRUE(m_client->wait_for_action_server(5s));
    std::optional<std::uint16_t> code;
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.result_callback = [&code](const auto & result) {code = result.result->error_code;};
    m_client->async_send_goal(goal, options);
    for (double time = 0.0; !code && time < 15.0; time += kPeriod) {
      if (onTime) {
        onTime(time);
      }
      spin(20ms);
    }
    EXPECT_TRUE(code.has_value());
    return code.value_or(99);
  }

  double m_x{0.0};
  double m_y{0.0};
  double m_yaw{0.0};
  double m_farthestTurn{0.0};
  bool m_isBraked{false};  // as collision_monitor does

private:
  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      if (!m_isBraked) {
        const auto & twist = m_command.twist;
        m_x += kPeriod * (twist.linear.x * std::cos(m_yaw) - twist.linear.y * std::sin(m_yaw));
        m_y += kPeriod * (twist.linear.x * std::sin(m_yaw) + twist.linear.y * std::cos(m_yaw));
        m_yaw += kPeriod * twist.angular.z;
        m_farthestTurn = std::max(m_farthestTurn, std::abs(m_yaw));
      }
      moveRobot();
      publishWorld();
      m_executor.spin_some();
      std::this_thread::sleep_for(std::chrono::duration<double>{kPeriod});
    }
  }

  void moveRobot()
  {
    geometry_msgs::msg::TransformStamped transform;
    m_lastMove = m_node->now();
    transform.header.stamp = m_lastMove;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_footprint";
    transform.transform.translation.x = m_x;
    transform.transform.translation.y = m_y;
    transform.transform.rotation.z = std::sin(0.5 * m_yaw);
    transform.transform.rotation.w = std::cos(0.5 * m_yaw);
    m_tf->setTransform(transform, "test");
  }

  void publishWorld()
  {
    m_costmap.header.stamp = m_node->now();
    m_costmapPublisher->publish(m_costmap);
    geometry_msgs::msg::PolygonStamped footprint;
    footprint.header.frame_id = "odom";
    footprint.header.stamp = m_lastMove;
    for (int i = 0; i < 16; ++i) {
      auto & point = footprint.polygon.points.emplace_back();
      point.x = static_cast<float>(m_x + kRadius * std::cos(i * M_PI / 8.0));
      point.y = static_cast<float>(m_y + kRadius * std::sin(i * M_PI / 8.0));
    }
    m_footprintPublisher->publish(footprint);
  }

  nav2::LifecycleNode::SharedPtr m_node{std::make_shared<nav2::LifecycleNode>("behavior_server")};
  rclcpp::Node::SharedPtr m_world{std::make_shared<rclcpp::Node>("world")};
  nav2::TransformBuffer::SharedPtr m_tf{nav2::create_transform_buffer(m_node)};
  nav2_costmap_2d::CostmapSubscriber m_costmapSubscriber{m_node, "costmap_raw"};
  nav2_costmap_2d::FootprintSubscriber m_footprintSubscriber{
    m_node, "footprint", *m_tf, "base_footprint", 0.5};
  std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> m_checker;
  nav2_msgs::msg::Costmap m_costmap;
  rclcpp::Time m_lastMove;
  nav2::Publisher<nav2_msgs::msg::Costmap>::SharedPtr m_costmapPublisher{
    m_node->create_publisher<nav2_msgs::msg::Costmap>(
      "costmap_raw", nav2::qos::LatchedPublisherQoS{})};
  nav2::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr m_footprintPublisher{
    m_node->create_publisher<geometry_msgs::msg::PolygonStamped>("footprint")};
  rclcpp::Publisher<GoalStatusArray>::SharedPtr m_navigation{
    m_world->create_publisher<GoalStatusArray>(
      "navigate_to_pose/_action/status", nav2::qos::LatchedPublisherQoS{})};
  geometry_msgs::msg::TwistStamped m_command;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr m_commands{
    m_world->create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::TwistStamped & command) {m_command = command;})};
  rclcpp_action::Client<Action>::SharedPtr m_client{
    rclcpp_action::create_client<Action>(m_world, "adjust_base")};
  AdjustBase m_behavior;
  rclcpp::executors::SingleThreadedExecutor m_executor;
};

TEST_F(AdjustBaseTest, GoesSidewaysWithoutTurning)
{
  EXPECT_EQ(run(0.0, 0.1), Action::Result::NONE);
  EXPECT_NEAR(m_x, 0.0, 0.012);
  EXPECT_NEAR(m_y, 0.1, 0.012);
  EXPECT_LT(m_farthestTurn, 0.01);
}

TEST_F(AdjustBaseTest, CorrectsTheHeadingOnTheWay)
{
  EXPECT_EQ(run(0.1, -0.05, 0.1), Action::Result::NONE);
  EXPECT_NEAR(m_x, 0.1, 0.012);
  EXPECT_NEAR(m_y, -0.05, 0.012);
  EXPECT_NEAR(m_yaw, 0.1, 0.035);
}

TEST_F(AdjustBaseTest, TurnsAsItGoesSideways)
{
  EXPECT_EQ(run(0.0, 0.05, 0.8), Action::Result::NONE);
  EXPECT_NEAR(m_x, 0.0, 0.012);
  EXPECT_NEAR(m_y, 0.05, 0.012);
  EXPECT_NEAR(m_yaw, 0.8, 0.035);
}

TEST_F(AdjustBaseTest, LeavesWhatIsFarToNavigation)
{
  EXPECT_EQ(run(0.5, 0.0), Action::Result::TOO_FAR);
  EXPECT_EQ(run(0.0, 0.0, 1.5), Action::Result::TOO_FAR);
  EXPECT_DOUBLE_EQ(m_x, 0.0);
}

TEST_F(AdjustBaseTest, DoesNotGoWhereItDoesNotFit)
{
  addWall(0.45);
  EXPECT_EQ(run(0.1, 0.0), Action::Result::NONE);
  EXPECT_EQ(run(0.2, 0.0), Action::Result::BLOCKED);
  EXPECT_NEAR(m_x, 0.1, 0.012);
}

TEST_F(AdjustBaseTest, WaitsForNavigationToEnd)
{
  sayNavigation(GoalStatus::STATUS_EXECUTING);
  EXPECT_EQ(run(0.1, 0.0), Action::Result::NAVIGATING);
  EXPECT_DOUBLE_EQ(m_x, 0.0);
  // The end of a goal may arrive after its result.
  const auto end = [this](double time) {
      if (time > 0.2) {
        sayNavigation(GoalStatus::STATUS_SUCCEEDED);
      }
    };
  EXPECT_EQ(run(0.1, 0.0, 0.0, end), Action::Result::NONE);
}

TEST_F(AdjustBaseTest, StopsIfNavigationStarts)
{
  const auto start = [this](double time) {
      if (time > 0.5) {
        sayNavigation(GoalStatus::STATUS_ACCEPTED);
      }
    };
  EXPECT_EQ(run(0.3, 0.0, 0.0, start), Action::Result::NAVIGATING);
  EXPECT_GT(m_x, 0.0);
  EXPECT_LT(m_x, 0.25);
}

TEST_F(AdjustBaseTest, GivesUpIfTheBaseDoesNotMove)
{
  m_isBraked = true;
  EXPECT_EQ(run(0.1, 0.0), Action::Result::TIMEOUT);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
