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
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "justina_navigation/follow_person_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;
using justina_interfaces::action::FollowPerson;
using justina_interfaces::msg::PersonArray;
using nav2_msgs::action::NavigateToPose;
using nav2_msgs::srv::ClearCostmapAroundPose;

/// The Skill with a Nav2 that only writes down its Goals and a robot that stays at (0, 0).
class FollowPersonServer : public testing::Test
{
protected:
  using Following = rclcpp_action::ClientGoalHandle<FollowPerson>;
  using Navigation = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  FollowPersonServer()
  {
    m_server->configure();
    m_server->activate();
    m_executor.add_node(m_server->get_node_base_interface());
    m_executor.add_node(m_node);
    geometry_msgs::msg::TransformStamped robot;
    robot.header.frame_id = "map";
    robot.child_frame_id = "base_footprint";
    robot.transform.rotation.w = 1.0;
    m_tf.sendTransform(robot);
    EXPECT_TRUE(spinUntil([this] {return m_client->action_server_is_ready();}));
  }

  bool spinUntil(const std::function<bool()> & isDone, std::chrono::milliseconds timeout = 5s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!isDone() && std::chrono::steady_clock::now() < end) {
      m_executor.spin_some();
      if (m_personX) {
        PersonArray people;
        auto & person = people.people.emplace_back();
        person.track_id = 3;
        person.pose.pose.position.x = *m_personX;
        m_people->publish(people);
      }
      rclcpp::sleep_for(10ms);
    }
    return isDone();
  }

  Following::SharedPtr follow()
  {
    FollowPerson::Goal goal;
    goal.lost_timeout_s = 1.0F;
    rclcpp_action::Client<FollowPerson>::SendGoalOptions options;
    options.feedback_callback =
      [this](Following::SharedPtr, std::shared_ptr<const FollowPerson::Feedback> feedback) {
        m_feedback = *feedback;
      };
    options.result_callback = [this](const Following::WrappedResult & result) {
        m_results.push_back(result);
      };
    auto handle = m_client->async_send_goal(goal, options);
    EXPECT_TRUE(spinUntil([&handle] {return handle.wait_for(0s) == std::future_status::ready;}));
    return handle.get();
  }

  std::optional<double> m_personX;  // somebody in front of the robot; nobody if empty
  std::vector<std::shared_ptr<Navigation>> m_navigations;
  int m_cancels{0};
  std::vector<double> m_cleared;  // x in the global costmap
  std::optional<FollowPerson::Feedback> m_feedback;
  std::vector<Following::WrappedResult> m_results;

  rclcpp::Node::SharedPtr m_node{std::make_shared<rclcpp::Node>("test")};
  rclcpp_action::Client<FollowPerson>::SharedPtr m_client{
    rclcpp_action::create_client<FollowPerson>(m_node, "navigation/follow_person")};

private:
  rclcpp::Publisher<PersonArray>::SharedPtr m_people{
    m_node->create_publisher<PersonArray>("perception/people", rclcpp::SensorDataQoS{})};
  tf2_ros::StaticTransformBroadcaster m_tf{m_node};
  rclcpp_action::Server<NavigateToPose>::SharedPtr m_nav2{
    rclcpp_action::create_server<NavigateToPose>(
      m_node, "navigate_to_pose",
      [](const auto &, const auto &) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [this](const auto &) {
        ++m_cancels;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<Navigation> navigation) {
        m_navigations.push_back(std::move(navigation));
      })};
  rclcpp::Service<ClearCostmapAroundPose>::SharedPtr m_costmap{
    m_node->create_service<ClearCostmapAroundPose>(
      "global_costmap/clear_around_pose_global_costmap",
      [this](
        const std::shared_ptr<ClearCostmapAroundPose::Request> request,
        std::shared_ptr<ClearCostmapAroundPose::Response>) {
        m_cleared.push_back(request->pose.pose.position.x);
      })};
  std::shared_ptr<justina_navigation::FollowPersonServer> m_server{
    std::make_shared<justina_navigation::FollowPersonServer>(
      rclcpp::NodeOptions{}.parameter_overrides(
        {{"follow_tree", "follow.xml"}, {"out_of_sight_s", 0.5}}))};
  rclcpp::executors::SingleThreadedExecutor m_executor;
};

TEST_F(FollowPersonServer, MovesTheGoalOfNav2WithThePerson)
{
  m_personX = 3.0;
  const auto following = follow();
  ASSERT_TRUE(spinUntil([this] {return m_navigations.size() == 1 && m_feedback;}));
  const auto goal = m_navigations[0]->get_goal();
  EXPECT_NEAR(goal->pose.pose.position.x, 2.0, 0.01);
  EXPECT_EQ(goal->pose.header.frame_id, "map");
  EXPECT_EQ(goal->behavior_tree, "follow.xml");
  EXPECT_EQ(m_feedback->person_id, "3");
  EXPECT_NEAR(m_feedback->distance_to_person, 3.0F, 0.01F);
  EXPECT_EQ(m_feedback->state, FollowPerson::Feedback::TRACKING);

  m_personX = 3.1;
  EXPECT_FALSE(spinUntil([this] {return m_navigations.size() > 1;}, 600ms));
  m_personX = 3.5;
  EXPECT_TRUE(spinUntil([this] {return m_navigations.size() > 1;}));

  m_client->async_cancel_goal(following);
  ASSERT_TRUE(spinUntil([this] {return !m_results.empty() && m_cancels > 0;}));
  EXPECT_EQ(m_results[0].code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(m_results[0].result->code, FollowPerson::Result::STOPPED);
  EXPECT_NEAR(m_results[0].result->last_person_pose.pose.position.x, 3.5, 0.01);
}

TEST_F(FollowPersonServer, ClearsTheCostmapsWhereThePersonWalked)
{
  m_personX = 3.0;
  follow();
  ASSERT_TRUE(spinUntil([this] {return m_feedback.has_value();}));
  m_personX = 3.5;
  EXPECT_FALSE(spinUntil([this] {return !m_cleared.empty();}, 300ms));  // still too close
  m_personX = 4.0;
  ASSERT_TRUE(spinUntil([this] {return m_cleared.size() == 1;}));
  EXPECT_NEAR(m_cleared[0], 3.0, 0.01);
  m_personX = 5.0;  // and the place that it left before is at 4.0
  ASSERT_TRUE(spinUntil([this] {return m_cleared.size() == 4;}));
  EXPECT_NEAR(m_cleared[1], 3.3, 0.01);
  EXPECT_NEAR(m_cleared[3], 3.9, 0.01);
}

TEST_F(FollowPersonServer, GoesWhereThePersonWasBeforeGivingUp)
{
  m_personX = 3.0;
  follow();
  ASSERT_TRUE(spinUntil([this] {return m_navigations.size() == 1;}));
  m_personX.reset();
  ASSERT_TRUE(spinUntil([this] {return m_navigations.size() == 2;}));
  EXPECT_NEAR(m_navigations[1]->get_goal()->pose.pose.position.x, 3.0, 0.01);
  // It does not give up on the way, but after waiting there.
  EXPECT_FALSE(spinUntil([this] {return !m_results.empty();}, 1500ms));
  EXPECT_EQ(m_feedback->state, FollowPerson::Feedback::REACQUIRING);
  m_navigations[1]->succeed(std::make_shared<NavigateToPose::Result>());
  ASSERT_TRUE(spinUntil([this] {return !m_results.empty();}));
  EXPECT_EQ(m_feedback->state, FollowPerson::Feedback::SEARCHING);
  EXPECT_EQ(m_results[0].code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(m_results[0].result->code, FollowPerson::Result::LOST);
}

TEST_F(FollowPersonServer, LosesThePersonIfNobodyIsThereOrThereIsNoWay)
{
  follow();
  ASSERT_TRUE(spinUntil([this] {return m_results.size() == 1;}));
  EXPECT_EQ(m_results[0].result->code, FollowPerson::Result::LOST);
  EXPECT_TRUE(m_navigations.empty());

  m_personX = 3.0;
  follow();
  ASSERT_TRUE(spinUntil([this] {return m_navigations.size() == 1;}));
  m_navigations[0]->abort(std::make_shared<NavigateToPose::Result>());
  ASSERT_TRUE(spinUntil([this] {return m_results.size() == 2;}));
  EXPECT_EQ(m_results[1].result->code, FollowPerson::Result::LOST);
}

TEST_F(FollowPersonServer, ANewGoalReplacesTheOldOne)
{
  m_personX = 3.0;
  follow();
  follow();
  ASSERT_TRUE(spinUntil([this] {return !m_results.empty();}));
  EXPECT_EQ(m_results[0].result->code, FollowPerson::Result::PREEMPTED);
  m_feedback.reset();
  EXPECT_TRUE(spinUntil([this] {return m_feedback.has_value();}));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
