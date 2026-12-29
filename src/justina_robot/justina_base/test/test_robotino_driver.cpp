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
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "justina_base/robotino_driver.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using justina_base::BaseConnection;
using justina_base::BaseReadings;
using justina_base::BaseVelocity;
using lifecycle_msgs::msg::State;
using namespace std::chrono_literals;

namespace
{

/// What the test and the driver see of the same base.
struct FakeBase
{
  bool isConnected{true};
  BaseReadings readings{.odometry = {}, .digitalInputs = std::vector<bool>(8, true),
    .hasContact = false};
  std::optional<BaseVelocity> written;
};

class FakeConnection final : public BaseConnection
{
public:
  explicit FakeConnection(std::shared_ptr<FakeBase> base)
  : m_base{std::move(base)} {}

  void connect(const std::string & /*address*/) override {}
  void disconnect() override {m_base->isConnected = false;}
  bool isConnected() const override {return m_base->isConnected;}
  BaseReadings read() override {return m_base->readings;}
  void write(const BaseVelocity & velocity) override {m_base->written = velocity;}

private:
  std::shared_ptr<FakeBase> m_base;
};

constexpr BaseVelocity kStill{};
constexpr BaseVelocity kForward{0.3, 0.0, 0.0};

class RobotinoDriverTest : public testing::Test
{
protected:
  void SetUp() override
  {
    m_driver = std::make_shared<justina_base::RobotinoDriver>(
      std::make_unique<FakeConnection>(m_base), rclcpp::NodeOptions{});
    m_executor.add_node(m_driver->get_node_base_interface());
    m_executor.add_node(m_mainComputer);
    ASSERT_EQ(m_driver->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(m_driver->activate().id(), State::PRIMARY_STATE_ACTIVE);
    // The first messages wait for the discovery.
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (m_commands->get_subscription_count() == 0 || !m_isStopped) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline);
      spin(20ms);
    }
  }

  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      m_executor.spin_some();
      rclcpp::sleep_for(5ms);
    }
  }

  /// Send forward commands for a while, stamped this long ago.
  void drive(std::chrono::milliseconds duration, std::chrono::milliseconds age = 0ms)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      geometry_msgs::msg::TwistStamped command;
      command.header.stamp = m_mainComputer->now() - rclcpp::Duration{age};
      command.twist.linear.x = kForward.x;
      m_commands->publish(command);
      spin(50ms);
    }
  }

  std::shared_ptr<FakeBase> m_base{std::make_shared<FakeBase>()};
  std::shared_ptr<justina_base::RobotinoDriver> m_driver;
  rclcpp::Node::SharedPtr m_mainComputer{std::make_shared<rclcpp::Node>("main_computer")};
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr m_commands{
    m_mainComputer->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10)};
  std::optional<bool> m_isStopped;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr m_stops{
    m_mainComputer->create_subscription<std_msgs::msg::Bool>(
      "emergency_stop", 10,
      [this](const std_msgs::msg::Bool & stop) {m_isStopped = stop.data;})};
  std::optional<nav_msgs::msg::Odometry> m_odometry;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometries{
    m_mainComputer->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10,
      [this](const nav_msgs::msg::Odometry & odometry) {m_odometry = odometry;})};
  rclcpp::executors::SingleThreadedExecutor m_executor;
};

}  // namespace

TEST_F(RobotinoDriverTest, ObeysAndStopsWhenCommandsStopArriving)
{
  drive(300ms);
  EXPECT_EQ(m_base->written, kForward);
  spin(700ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, DropsCommandsThatArriveTooOld)
{
  drive(300ms, 600ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, StopsWithTheButtonAndTellsIt)
{
  drive(300ms);
  EXPECT_EQ(m_isStopped, false);
  m_base->readings.digitalInputs[6] = false;
  drive(100ms);
  EXPECT_EQ(m_base->written, kStill);
  EXPECT_EQ(m_isStopped, true);
}

TEST_F(RobotinoDriverTest, WaitsForANewCommandWhenTheButtonIsReleased)
{
  drive(200ms);
  m_base->readings.digitalInputs[6] = false;
  spin(60ms);
  m_base->readings.digitalInputs[6] = true;
  spin(60ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, StaysStillUntilItKnowsTheButton)
{
  m_base->readings.digitalInputs.clear();
  drive(200ms);
  EXPECT_EQ(m_base->written, kStill);
  EXPECT_EQ(m_isStopped, true);
}

TEST_F(RobotinoDriverTest, StopsWhileTheBumperTouches)
{
  m_base->readings.hasContact = true;
  drive(200ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, ForgetsTheCommandWhenTheBaseIsLost)
{
  drive(200ms);
  m_base->isConnected = false;
  spin(60ms);
  m_base->isConnected = true;
  spin(60ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, StopsTheBaseWhenDeactivated)
{
  drive(200ms);
  m_driver->deactivate();
  EXPECT_EQ(m_base->written, kStill);
  drive(200ms);
  EXPECT_EQ(m_base->written, kStill);
}

TEST_F(RobotinoDriverTest, PublishesTheOdometryOfTheBase)
{
  m_base->readings.odometry = justina_base::BaseOdometry{1.0, 2.0, 3.14159265, {0.1, 0.2, 0.3}};
  spin(200ms);
  ASSERT_TRUE(m_odometry);
  EXPECT_EQ(m_odometry->header.frame_id, "odom");
  EXPECT_EQ(m_odometry->child_frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(m_odometry->pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(m_odometry->pose.pose.position.y, 2.0);
  EXPECT_NEAR(m_odometry->pose.pose.orientation.z, 1.0, 1e-6);
  EXPECT_DOUBLE_EQ(m_odometry->twist.twist.angular.z, 0.3);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
