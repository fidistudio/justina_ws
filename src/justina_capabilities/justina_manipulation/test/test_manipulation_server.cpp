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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "justina_manipulation/manipulation_server.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;
using justina_interfaces::msg::Arm;
using justina_interfaces::msg::ManipulationOutcome;
using lifecycle_msgs::msg::State;
using moveit_msgs::action::MoveGroup;
using moveit_msgs::msg::MoveItErrorCodes;
using MoveToNamedPose = justina_interfaces::action::MoveToNamedPose;

namespace
{

/// ManipulationServer with a fake move_group, which finishes a motion when the
/// test says so and cancels it when asked.
class ManipulationServerTest : public ::testing::Test
{
protected:
  using ClientHandle = rclcpp_action::ClientGoalHandle<MoveToNamedPose>;
  using MoveHandle = rclcpp_action::ServerGoalHandle<MoveGroup>;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  ManipulationServerTest()
  {
    m_moveGroup = rclcpp_action::create_server<MoveGroup>(
      m_robot, "move_action",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveGroup::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<MoveHandle> &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<MoveHandle> & handle) {
        m_group = handle->get_goal()->request.group_name;
        m_hasStarted = true;
        m_motion = std::jthread{[this, handle] {move(handle);}};
      });
    m_jointTimer = m_robot->create_wall_timer(
      10ms, [this] {
        sensor_msgs::msg::JointState state;
        state.header.stamp = m_robot->now();
        state.name = {"arm_left_1_joint"};
        state.position = {0.0};
        state.velocity = {m_armSpeed};
        m_joints->publish(state);
      });
    m_executor.add_node(m_manipulation->get_node_base_interface());
    m_executor.add_node(m_robot);
    m_spinner = std::jthread{[this] {m_executor.spin();}};
  }

  ~ManipulationServerTest() override
  {
    m_isMoving = false;
    m_executor.cancel();
  }

  void move(const std::shared_ptr<MoveHandle> & handle)
  {
    while (m_isMoving && !handle->is_canceling()) {
      std::this_thread::sleep_for(1ms);
    }
    auto result = std::make_shared<MoveGroup::Result>();
    if (handle->is_canceling()) {
      m_wasCanceled = true;
      result->error_code.val = MoveItErrorCodes::PREEMPTED;
      handle->canceled(result);
    } else if (m_errorCode == MoveItErrorCodes::SUCCESS) {
      result->error_code.val = m_errorCode;
      handle->succeed(result);
    } else {
      result->error_code.val = m_errorCode;
      handle->abort(result);
    }
  }

  void activate()
  {
    ASSERT_EQ(m_manipulation->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(m_manipulation->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(m_client->wait_for_action_server(5s));
  }

  template<class Future>
  static auto get(Future future)
  {
    if (future.wait_for(5s) != std::future_status::ready) {
      throw std::runtime_error{"no answer"};
    }
    return future.get();
  }

  /// Sends a Goal and returns once move_group works on it.
  ClientHandle::SharedPtr startMoving()
  {
    m_isMoving = true;
    const auto handle = send("greet");
    while (!m_hasStarted) {
      std::this_thread::sleep_for(1ms);
    }
    return handle;
  }

  /// The handle of an accepted Goal, or nullptr if it was rejected.
  ClientHandle::SharedPtr send(const std::string & name, std::uint8_t arm = Arm::ANY)
  {
    MoveToNamedPose::Goal goal;
    goal.name = name;
    goal.arm.value = arm;
    return get(m_client->async_send_goal(goal));
  }

  ClientHandle::WrappedResult resultOf(const ClientHandle::SharedPtr & handle)
  {
    return get(m_client->async_get_result(handle));
  }

  std::shared_ptr<justina_manipulation::ManipulationServer> m_manipulation{
    std::make_shared<justina_manipulation::ManipulationServer>(
      rclcpp::NodeOptions{}.parameter_overrides(
        {{"poses_file", POSES_FILE}, {"motion_timeout_s", 1.0}, {"move_group_timeout_s", 5.0}}))};
  rclcpp::Node::SharedPtr m_robot{std::make_shared<rclcpp::Node>("fake_robot")};
  rclcpp_action::Client<MoveToNamedPose>::SharedPtr m_client{
    rclcpp_action::create_client<MoveToNamedPose>(m_robot, "manipulation/move_to_named_pose")};
  rclcpp_action::Server<MoveGroup>::SharedPtr m_moveGroup;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr m_joints{
    m_robot->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1)};
  rclcpp::TimerBase::SharedPtr m_jointTimer;
  std::atomic<double> m_armSpeed{0.0};  // rad/s
  std::string m_group;
  std::atomic<std::int32_t> m_errorCode{MoveItErrorCodes::SUCCESS};
  std::atomic<bool> m_isMoving{false};
  std::atomic<bool> m_hasStarted{false};
  std::atomic<bool> m_wasCanceled{false};
  rclcpp::executors::MultiThreadedExecutor m_executor{rclcpp::ExecutorOptions{}, 3};
  std::jthread m_motion;
  std::jthread m_spinner;
};

}  // namespace

TEST_F(ManipulationServerTest, MovesTheGroupOfThePose)
{
  activate();

  EXPECT_EQ(resultOf(send("greet")).result->outcome.code, ManipulationOutcome::SUCCEEDED);
  EXPECT_EQ(m_group, "torso");
  EXPECT_EQ(
    resultOf(send("ready", Arm::LEFT)).result->outcome.code, ManipulationOutcome::SUCCEEDED);
  EXPECT_EQ(m_group, "arm_left");
}

TEST_F(ManipulationServerTest, RejectsWhatItCannotDo)
{
  activate();
  EXPECT_FALSE(send("dance"));

  m_manipulation->deactivate();
  EXPECT_FALSE(send("greet"));
}

TEST_F(ManipulationServerTest, SaysWhyItDidNotMove)
{
  activate();
  m_errorCode = MoveItErrorCodes::GOAL_IN_COLLISION;

  const auto result = resultOf(send("ready"));

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);  // the Skill did answer
  EXPECT_EQ(result.result->outcome.code, ManipulationOutcome::COLLISION);
}

TEST_F(ManipulationServerTest, TakesOneGoalAtATime)
{
  activate();
  const auto first = startMoving();

  EXPECT_EQ(resultOf(send("ready")).result->outcome.code, ManipulationOutcome::ARM_BUSY);

  m_isMoving = false;
  EXPECT_EQ(resultOf(first).result->outcome.code, ManipulationOutcome::SUCCEEDED);
}

TEST_F(ManipulationServerTest, CancelingStopsTheArms)
{
  activate();
  const auto handle = startMoving();
  get(m_client->async_cancel_goal(handle));

  const auto result = resultOf(handle);

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.result->outcome.code, ManipulationOutcome::PREEMPTED);
  EXPECT_TRUE(m_wasCanceled);
}

TEST_F(ManipulationServerTest, DeactivatingStopsTheArms)
{
  activate();
  const auto handle = startMoving();

  EXPECT_EQ(m_manipulation->deactivate().id(), State::PRIMARY_STATE_INACTIVE);

  EXPECT_TRUE(m_wasCanceled);
  EXPECT_EQ(resultOf(handle).code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(ManipulationServerTest, WaitsForTheArmsToStopBeforePlanning)
{
  activate();
  m_armSpeed = 0.5;
  std::this_thread::sleep_for(100ms);  // for the server to hear it

  const auto handle = send("ready");
  std::this_thread::sleep_for(200ms);
  EXPECT_FALSE(m_hasStarted);

  m_armSpeed = 0.0;
  EXPECT_EQ(resultOf(handle).result->outcome.code, ManipulationOutcome::SUCCEEDED);
}

TEST_F(ManipulationServerTest, StopsAMotionThatTakesTooLong)
{
  activate();
  m_isMoving = true;

  EXPECT_EQ(resultOf(send("greet")).result->outcome.code, ManipulationOutcome::TIMEOUT);
  EXPECT_TRUE(m_wasCanceled);
}

TEST(ManipulationServerAlone, DoesNotStartWithWrongParameters)
{
  rclcpp::init(0, nullptr);
  for (const rclcpp::Parameter & wrong : {
    rclcpp::Parameter{"close_route", std::vector<std::string>{"carry", "no_such_pose"}},
    rclcpp::Parameter{"open_route", std::vector<std::string>{}},
    rclcpp::Parameter{"carry_speed", 1.5}, rclcpp::Parameter{"lift_m", -0.05},
    rclcpp::Parameter{"grasp_tries", 0}})
  {
    justina_manipulation::ManipulationServer server{
      rclcpp::NodeOptions{}.parameter_overrides({{"poses_file", POSES_FILE}, wrong})};
    EXPECT_EQ(server.configure().id(), State::PRIMARY_STATE_UNCONFIGURED) << wrong.get_name();
  }
  rclcpp::shutdown();
}

TEST(ManipulationServerAlone, DoesNotStartWithoutPosesOrMoveGroup)
{
  rclcpp::init(0, nullptr);
  justina_manipulation::ManipulationServer withoutPoses{rclcpp::NodeOptions{}};
  EXPECT_EQ(withoutPoses.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);

  justina_manipulation::ManipulationServer withoutMoveGroup{
    rclcpp::NodeOptions{}.parameter_overrides(
      {{"poses_file", POSES_FILE}, {"move_group_timeout_s", 0.1}})};
  EXPECT_EQ(withoutMoveGroup.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(withoutMoveGroup.activate().id(), State::PRIMARY_STATE_INACTIVE);
  rclcpp::shutdown();
}
