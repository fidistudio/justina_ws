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
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "justina_gaze/gaze_server.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;
using Gaze = justina_interfaces::action::Gaze;
using lifecycle_msgs::msg::State;

namespace
{

/// GazeServer with a fake robot: a head controller that obeys at once and the
/// transforms of a head 1.2 m above the base.
class GazeServerTest : public ::testing::Test
{
protected:
  using ClientHandle = rclcpp_action::ClientGoalHandle<Gaze>;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  GazeServerTest()
  : m_gaze{std::make_shared<justina_gaze::GazeServer>(
        rclcpp::NodeOptions{}.parameter_overrides(
          {{"track_rate_hz", 50.0}, {"hold_time_s", 0.5}, {"stuck_timeout_s", 0.5},
            {"target_lost_timeout_s", 0.3}}))},
    m_robot{std::make_shared<rclcpp::Node>("fake_robot")},
    m_client{rclcpp_action::create_client<Gaze>(m_robot, "gaze")},
    m_jointStates{m_robot->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1)},
    m_broadcaster{*m_robot}
  {
    m_controller = m_robot->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "head_controller/joint_trajectory", 1,
      [this](const trajectory_msgs::msg::JointTrajectory & trajectory) {
        if (!m_isBroken) {
          m_position = trajectory.points.back().positions;
        }
      });
    m_timer = m_robot->create_wall_timer(
      10ms, [this] {
        sensor_msgs::msg::JointState state;
        state.name = {"other_joint", "head_pan_joint", "head_tilt_joint"};
        state.position = {9.0, m_position[0], m_position[1]};
        m_jointStates->publish(state);
      });
    m_broadcaster.sendTransform(
      std::vector{
        makeTransform("odom", "base_footprint", 0.0),
        makeTransform("base_footprint", "neck_link", 1.0),
        makeTransform("neck_link", "head_frame_link", 0.2),
        makeTransform("head_frame_link", "camera_color_frame", 0.1)});
    m_executor.add_node(m_gaze->get_node_base_interface());
    m_executor.add_node(m_robot);
  }

  static geometry_msgs::msg::TransformStamped makeTransform(
    const std::string & parent, const std::string & child, double height)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.z = height;
    return transform;
  }

  void activate()
  {
    ASSERT_EQ(m_gaze->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(m_gaze->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(spinUntil([this] {return m_client->action_server_is_ready();}));
  }

  bool spinUntil(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 5s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!condition() && std::chrono::steady_clock::now() < deadline) {
      m_executor.spin_some(5ms);
    }
    return condition();
  }

  /// The handle of an accepted Goal, or nullptr if it was rejected.
  ClientHandle::SharedPtr send(const Gaze::Goal & goal)
  {
    auto future = m_client->async_send_goal(goal);
    EXPECT_TRUE(spinUntil([&future] {return future.wait_for(0s) == std::future_status::ready;}));
    return future.get();
  }

  ClientHandle::WrappedResult resultOf(const ClientHandle::SharedPtr & handle)
  {
    auto future = m_client->async_get_result(handle);
    EXPECT_TRUE(spinUntil([&future] {return future.wait_for(0s) == std::future_status::ready;}));
    return future.get();
  }

  static Gaze::Goal makeFixed(float pan, std::uint8_t priority = Gaze::Goal::PRIORITY_NORMAL)
  {
    Gaze::Goal goal;
    goal.mode = Gaze::Goal::FIXED;
    goal.pan = pan;
    goal.priority = priority;
    return goal;
  }

  static Gaze::Goal makeAlongPath(std::uint8_t priority = Gaze::Goal::PRIORITY_NORMAL)
  {
    Gaze::Goal goal;
    goal.mode = Gaze::Goal::LOOK_ALONG_PATH;
    goal.priority = priority;
    return goal;
  }

  [[nodiscard]] bool isAt(double pan, double tilt) const
  {
    return std::abs(m_position[0] - pan) < 0.05 && std::abs(m_position[1] - tilt) < 0.05;
  }

  std::vector<double> m_position{0.2, 0.2};
  bool m_isBroken{false};
  std::shared_ptr<justina_gaze::GazeServer> m_gaze;
  rclcpp::Node::SharedPtr m_robot;
  rclcpp_action::Client<Gaze>::SharedPtr m_client;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr m_jointStates;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr m_controller;
  rclcpp::TimerBase::SharedPtr m_timer;
  tf2_ros::StaticTransformBroadcaster m_broadcaster;
  rclcpp::executors::SingleThreadedExecutor m_executor;
};

}  // namespace

TEST_F(GazeServerTest, GoesIdleWhenActivated)
{
  activate();
  EXPECT_TRUE(spinUntil([this] {return isAt(0.0, -0.3);}));
}

TEST_F(GazeServerTest, HoldsTheTargetAndThenGoesIdle)
{
  activate();
  const auto goal = send(makeFixed(0.7F));
  ASSERT_TRUE(goal);
  const auto result = resultOf(goal);
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(result.result->code, Gaze::Result::SUCCEEDED);
  EXPECT_TRUE(isAt(0.7, 0.0));
  EXPECT_FALSE(spinUntil([this] {return !isAt(0.7, 0.0);}, 300ms));
  EXPECT_TRUE(spinUntil([this] {return isAt(0.0, -0.3);}));
}

TEST_F(GazeServerTest, LooksAtAPoint)
{
  activate();
  Gaze::Goal request;
  request.mode = Gaze::Goal::LOOK_AT_POINT;
  request.point.header.frame_id = "base_footprint";
  request.point.point.x = 1.0;
  request.point.point.y = 1.0;
  request.point.point.z = 1.3;  // as high as the camera
  const auto goal = send(request);
  ASSERT_TRUE(goal);
  EXPECT_EQ(resultOf(goal).result->code, Gaze::Result::SUCCEEDED);
  EXPECT_TRUE(isAt(M_PI_4, 0.0));
}

TEST_F(GazeServerTest, StopsAtTheLimitAndReportsIt)
{
  activate();
  const auto goal = send(makeFixed(3.0F));
  ASSERT_TRUE(goal);
  EXPECT_EQ(resultOf(goal).result->code, Gaze::Result::OUT_OF_RANGE);
  EXPECT_TRUE(isAt(1.57, 0.0));
}

TEST_F(GazeServerTest, HigherOrEqualPriorityWins)
{
  activate();
  const auto path = send(makeAlongPath());
  ASSERT_TRUE(path);
  EXPECT_FALSE(send(makeFixed(0.5F, Gaze::Goal::PRIORITY_LOW)));

  const auto samePriority = send(makeAlongPath());
  ASSERT_TRUE(samePriority);
  const auto replaced = resultOf(path);
  EXPECT_EQ(replaced.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(replaced.result->code, Gaze::Result::PREEMPTED);

  EXPECT_TRUE(send(makeAlongPath(Gaze::Goal::PRIORITY_HIGH)));
  EXPECT_EQ(resultOf(samePriority).result->code, Gaze::Result::PREEMPTED);
}

TEST_F(GazeServerTest, GoesIdleAfterACancel)
{
  activate();
  const auto goal = send(makeAlongPath());
  ASSERT_TRUE(goal);
  // The floor 1.5 m ahead, seen from 1.3 m: about -0.71 rad.
  EXPECT_TRUE(spinUntil([this] {return isAt(0.0, -0.71);}));
  m_client->async_cancel_goal(goal);
  EXPECT_EQ(resultOf(goal).code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(spinUntil([this] {return isAt(0.0, -0.3);}));
}

TEST_F(GazeServerTest, ReportsAPersonNobodySees)
{
  activate();
  Gaze::Goal request;
  request.mode = Gaze::Goal::TRACK_PERSON;
  EXPECT_FALSE(send(request));  // without person_id
  request.person_id = "ana";
  const auto goal = send(request);
  ASSERT_TRUE(goal);
  EXPECT_EQ(resultOf(goal).result->code, Gaze::Result::TARGET_LOST);
}

TEST_F(GazeServerTest, AbortsWhenTheHeadDoesNotMove)
{
  activate();
  ASSERT_TRUE(spinUntil([this] {return isAt(0.0, -0.3);}));
  m_isBroken = true;
  const auto goal = send(makeFixed(0.7F));
  ASSERT_TRUE(goal);
  EXPECT_EQ(resultOf(goal).code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(GazeServerTest, DoesNotActivateWithoutController)
{
  m_controller.reset();
  EXPECT_EQ(m_gaze->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(m_gaze->activate().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(GazeServerTest, RejectsGoalsWhileInactiveAndCanStartAgain)
{
  activate();
  EXPECT_EQ(m_gaze->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(send(makeFixed(0.7F)));
  EXPECT_EQ(m_gaze->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  activate();
  EXPECT_TRUE(send(makeFixed(0.7F)));
}
