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

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "justina_manipulation/manipulation_server.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;
using control_msgs::action::ParallelGripperCommand;
using justina_interfaces::msg::Arm;
using justina_interfaces::msg::ManipulationOutcome;
using moveit_msgs::action::ExecuteTrajectory;
using moveit_msgs::action::MoveGroup;
using moveit_msgs::msg::MoveItErrorCodes;
using testing::ElementsAre;
using MoveToNamedPose = justina_interfaces::action::MoveToNamedPose;
using Pick = justina_interfaces::action::Pick;
using Place = justina_interfaces::action::Place;

namespace
{

constexpr double kInFront{0.1};  // rad of the shoulder, with the hand in front of an object
constexpr double kAroundACan{0.25};  // rad of the fingers

/// ManipulationServer with a robot that reaches everything and moves at once.
/// Its fingers stop at the angles that the test says.
class PickTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  PickTest()
  {
    serveMotions();
    serveMoveIt();
    publishPosture();
    m_executor.add_node(m_manipulation->get_node_base_interface());
    m_executor.add_node(m_robot);
    m_spinner = std::jthread{[this] {m_executor.spin();}};
  }

  ~PickTest() override {m_executor.cancel();}

  void SetUp() override
  {
    m_manipulation->configure();
    m_manipulation->activate();
    ASSERT_TRUE(m_client->wait_for_action_server(5s));
  }

  /// An Action server that answers every Goal at once.
  template<class ActionT, class Answer>
  void serve(const std::string & name, Answer answer)
  {
    using Handle = std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>;
    m_servers.push_back(
      rclcpp_action::create_server<ActionT>(
        m_robot, name,
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const Handle &) {return rclcpp_action::CancelResponse::ACCEPT;},
        [answer](const Handle & handle) {
          auto result = std::make_shared<typename ActionT::Result>();
          answer(*handle->get_goal(), *result);
          handle->succeed(result);
        }));
  }

  template<class ServiceT, class Answer>
  void answer(const std::string & name, Answer answer)
  {
    m_services.push_back(
      m_robot->create_service<ServiceT>(
        name,
        [answer](const typename ServiceT::Request::SharedPtr,
        typename ServiceT::Response::SharedPtr response) {answer(*response);}));
  }

  void serveMotions()
  {
    serve<MoveGroup>(
      "move_action", [this](const auto & goal, auto & result) {
        const bool isDirect = goal.request.planner_id == "PTP";
        const bool isBlocked = goal.request.group_name == m_blockedArm ||
        (isDirect && m_isDirectBlocked) || m_blockedMotions-- > 0 || torsoOf(goal) > m_ceiling;
        result.error_code.val =
        isBlocked ? MoveItErrorCodes::PLANNING_FAILED : MoveItErrorCodes::SUCCESS;
        if (goal.planning_options.plan_only && m_firstStart.empty()) {
          m_firstStart = goal.request.start_state.joint_state.name;
        }
        const bool isMotion = !isBlocked && !goal.planning_options.plan_only;
        m_hasMoved = m_hasMoved || isMotion;
        if (isMotion && goal.request.group_name == "torso") {
          ++m_torsoMotions;
        }
        const auto & joints = goal.request.goal_constraints.front().joint_constraints;
        if (isMotion && isDirect && goal.request.group_name == "arm_left" && !joints.empty()) {
          const std::scoped_lock lock{m_mutex};
          m_shoulders.push_back(joints.front().position);
          m_speeds.push_back(goal.request.max_velocity_scaling_factor);
        }
        m_hasMovedAllAtOnce = m_hasMovedAllAtOnce ||
        (isMotion && goal.request.group_name == "upper_body");
        m_hasOpenedArm = m_hasOpenedArm ||
        (isMotion && !isDirect && goal.request.group_name.starts_with("arm_"));
      });
    serve<ExecuteTrajectory>(
      "execute_trajectory", [this](const auto & goal, auto & result) {
        m_executedJoints = goal.trajectory.joint_trajectory.joint_names.size();
        result.error_code.val = MoveItErrorCodes::SUCCESS;
      });
    for (const std::string side : {"left", "right"}) {
      serve<ParallelGripperCommand>(
        "gripper_" + side + "_controller/gripper_cmd", [this](const auto & goal, auto & result) {
          const double angle = goal.command.position.front();
          m_fingerCommand = angle;
          m_isDirectBlocked = m_isDirectBlocked || (m_isBlockedOnceOpen && angle > 0.0);
          result.reached_goal = angle > 0.0;
          result.state.position = {angle > 0.0 ? angle : nextStop()};
        });
    }
  }

  /// An arm with the hand in front of an object, close to over_edge.
  static void setInFront(
    const std::string & arm, std::vector<std::string> & names, std::vector<double> & positions)
  {
    constexpr std::array kJoints{kInFront, 0.0, 0.0, 1.55, 0.0, 0.0};
    for (std::size_t i = 0; i < kJoints.size(); ++i) {
      names.push_back(arm + "_" + std::to_string(i + 1) + "_joint");
      positions.push_back(kJoints[i]);
    }
  }

  /// m of the torso where a plan starts, if it does not start where the robot is.
  static double torsoOf(const MoveGroup::Goal & goal)
  {
    const auto & start = goal.request.start_state.joint_state;
    const auto torso = std::ranges::find(start.name, "torso_joint");
    return torso == start.name.end() ?
           0.0 : start.position[static_cast<std::size_t>(torso - start.name.begin())];
  }

  void serveMoveIt()
  {
    answer<moveit_msgs::srv::GetPositionIK>(
      "compute_ik", [this](auto & response) {
        auto & joints = response.solution.joint_state;
        for (const std::string arm : {"arm_left", "arm_right"}) {
          setInFront(arm, joints.name, joints.position);
        }
        response.error_code.val =
        m_isInReach ? MoveItErrorCodes::SUCCESS : MoveItErrorCodes::NO_IK_SOLUTION;
      });
    answer<moveit_msgs::srv::GetPositionFK>(
      "compute_fk", [](auto & response) {response.pose_stamped.resize(1);});
    using GetCartesianPath = moveit_msgs::srv::GetCartesianPath;
    m_services.push_back(
      m_robot->create_service<GetCartesianPath>(
        "compute_cartesian_path", [](
          const GetCartesianPath::Request::SharedPtr request,
          GetCartesianPath::Response::SharedPtr response) {
          auto & line = response->solution.joint_trajectory;
          setInFront(request->group_name, line.joint_names, line.points.emplace_back().positions);
          response->fraction = 1.0;
        }));
    answer<moveit_msgs::srv::GetPlanningScene>("get_planning_scene", [](auto &) {});
    answer<moveit_msgs::srv::ApplyPlanningScene>(
      "apply_planning_scene", [](auto & response) {response.success = true;});
    answer<moveit_msgs::srv::GetStateValidity>(
      "check_state_validity", [this](auto & response) {response.valid = m_isWayFree;});
    answer<std_srvs::srv::Empty>("clear_octomap", [](auto &) {});
  }

  /// Up 30 cm in 12 s.
  void publishPosture()
  {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    for (const auto & [side, y] : {std::pair{"left", 0.22}, std::pair{"right", -0.22}}) {
      auto & shoulder = transforms.emplace_back();
      shoulder.header.frame_id = "base_footprint";
      shoulder.child_frame_id = std::string{"arm_"} + side + "_1_link";
      shoulder.transform.translation.y = y;
      shoulder.transform.translation.z = 0.85;
    }
    m_transforms.sendTransform(transforms);
    m_jointTimer = m_robot->create_wall_timer(
      20ms, [this] {
        sensor_msgs::msg::JointState joints;
        joints.name = {"torso_joint", "gripper_left_left_finger_joint"};
        joints.position = {0.0, m_leftFinger};
        m_joints->publish(joints);
      });
  }

  /// The last angle stays: the fingers keep pressing.
  double nextStop()
  {
    const std::scoped_lock lock{m_mutex};
    const double angle = m_stops.front();
    if (m_stops.size() > 1) {
      m_stops.pop_front();
    }
    m_leftFinger = angle;
    return angle;
  }

  void setStops(std::deque<double> angles)
  {
    const std::scoped_lock lock{m_mutex};
    m_stops = std::move(angles);
  }

  /// Whether the last command to the grippers, which nobody waits for, closes them
  /// without pressing.
  bool restsTheGripper()
  {
    for (int check = 0; check < 100; ++check) {
      if (m_fingerCommand > 0.0 && m_fingerCommand < 0.2) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  template<class Future>
  static auto get(Future future)
  {
    if (future.wait_for(15s) != std::future_status::ready) {
      throw std::runtime_error{"no answer"};
    }
    return future.get();
  }

  /// Picks a can on the left of the robot.
  ManipulationOutcome pick(
    std::uint8_t arm = Arm::ANY, bool mayOpenArm = false)
  {
    std::this_thread::sleep_for(100ms);  // the posture arrives
    Pick::Goal goal;
    goal.object_id = "coke";
    goal.object_pose.header.frame_id = "base_footprint";
    goal.object_pose.pose.position.x = 0.5;
    goal.object_pose.pose.position.y = 0.2;
    goal.object_pose.pose.position.z = 0.81;
    goal.object_size.x = goal.object_size.y = 0.065;
    goal.object_size.z = 0.12;
    goal.arm.value = arm;
    goal.may_open_arm = mayOpenArm;
    const auto handle = get(m_client->async_send_goal(goal));
    if (!handle) {
      throw std::runtime_error{"rejected"};
    }
    return get(m_client->async_get_result(handle)).result->outcome;
  }

  ManipulationOutcome goTo(const std::string & pose)
  {
    MoveToNamedPose::Goal goal;
    goal.name = pose;
    const auto handle = get(m_moveClient->async_send_goal(goal));
    if (!handle) {
      throw std::runtime_error{"rejected"};
    }
    return get(m_moveClient->async_get_result(handle)).result->outcome;
  }

  /// Leaves it a bit farther to the right.
  ManipulationOutcome place()
  {
    Place::Goal goal;
    auto & placement = goal.placements.emplace_back();
    placement.header.frame_id = "base_footprint";
    placement.pose.position.x = 0.5;
    placement.pose.position.y = 0.1;
    placement.pose.position.z = 0.75;
    const auto handle = get(m_placeClient->async_send_goal(goal));
    if (!handle) {
      throw std::runtime_error{"rejected"};
    }
    return get(m_placeClient->async_get_result(handle)).result->outcome;
  }

  std::shared_ptr<justina_manipulation::ManipulationServer> m_manipulation{
    std::make_shared<justina_manipulation::ManipulationServer>(
      rclcpp::NodeOptions{}.parameter_overrides({{"poses_file", POSES_FILE}}))};
  rclcpp::Node::SharedPtr m_robot{std::make_shared<rclcpp::Node>("fake_robot")};
  rclcpp_action::Client<Pick>::SharedPtr m_client{
    rclcpp_action::create_client<Pick>(m_robot, "manipulation/pick")};
  rclcpp_action::Client<MoveToNamedPose>::SharedPtr m_moveClient{
    rclcpp_action::create_client<MoveToNamedPose>(m_robot, "manipulation/move_to_named_pose")};
  rclcpp_action::Client<Place>::SharedPtr m_placeClient{
    rclcpp_action::create_client<Place>(m_robot, "manipulation/place")};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr m_joints{
    m_robot->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1)};
  tf2_ros::StaticTransformBroadcaster m_transforms{*m_robot};
  rclcpp::TimerBase::SharedPtr m_jointTimer;
  std::vector<rclcpp_action::ServerBase::SharedPtr> m_servers;
  std::vector<rclcpp::ServiceBase::SharedPtr> m_services;
  std::mutex m_mutex;
  std::deque<double> m_stops{kAroundACan};
  std::vector<double> m_shoulders;  // rad, of the poses where the left arm went directly
  std::vector<double> m_speeds;     // and how fast
  std::atomic<double> m_leftFinger{0.0};
  std::atomic<bool> m_isInReach{true};
  std::atomic<int> m_blockedMotions{0};
  std::atomic<double> m_ceiling{1.0};  // m of the torso: higher, what she holds hits a shelf
  std::atomic<bool> m_isDirectBlocked{false};
  std::atomic<bool> m_hasMoved{false};
  std::atomic<bool> m_hasOpenedArm{false};
  std::atomic<int> m_torsoMotions{0};
  std::atomic<bool> m_hasMovedAllAtOnce{false};
  std::atomic<bool> m_isWayFree{true};  // of the arms along with the torso
  std::atomic<std::size_t> m_executedJoints{0};
  std::atomic<double> m_fingerCommand{0.0};  // rad
  std::atomic<bool> m_isBlockedOnceOpen{false};
  std::string m_blockedArm;
  std::vector<std::string> m_firstStart;  // joints of the first plan
  rclcpp::executors::MultiThreadedExecutor m_executor{rclcpp::ExecutorOptions{}, 3};
  std::jthread m_spinner;
};

}  // namespace

TEST_F(PickTest, TakesTheObjectWithTheNearestArm)
{
  const auto outcome = pick();

  EXPECT_EQ(outcome.code, ManipulationOutcome::SUCCEEDED) << outcome.message;
  EXPECT_EQ(outcome.arm_used, "left_arm");
  EXPECT_EQ(pick(Arm::LEFT).code, ManipulationOutcome::ARM_BUSY);  // it holds the can
}

TEST_F(PickTest, SaysThatTheGripperClosedOnNothing)
{
  setStops({0.0});

  EXPECT_EQ(pick().code, ManipulationOutcome::GRASP_FAILED);
  EXPECT_TRUE(restsTheGripper());
  setStops({kAroundACan});
  EXPECT_EQ(pick(Arm::LEFT).code, ManipulationOutcome::SUCCEEDED);  // the arm is free
}

TEST_F(PickTest, SaysThatTheGripperDoesNotMove)
{
  setStops({1.0});

  EXPECT_EQ(pick().code, ManipulationOutcome::GRASP_FAILED);
}

TEST_F(PickTest, NoticesThatTheObjectSlipped)
{
  setStops({kAroundACan, 0.0});  // while lifting
  EXPECT_EQ(pick().code, ManipulationOutcome::GRASP_FAILED);

  setStops({kAroundACan, kAroundACan, 0.0});  // while folding the arm
  EXPECT_EQ(pick().code, ManipulationOutcome::GRASP_FAILED);

  setStops({kAroundACan});
  EXPECT_EQ(pick(Arm::LEFT).code, ManipulationOutcome::SUCCEEDED);  // the arm is free
}

TEST_F(PickTest, GoesAndComesBackByTheRouteOfTheParameters)
{
  m_manipulation->deactivate();
  m_manipulation->cleanup();
  m_manipulation->set_parameters(
    {{"close_route", std::vector<std::string>{"carry", "raised", "over_edge"}},
      {"carry_speed", 0.25}});
  m_manipulation->configure();
  m_manipulation->activate();
  ASSERT_TRUE(m_client->wait_for_action_server(5s));

  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  const std::scoped_lock lock{m_mutex};
  // carry, raised and over_edge, and back with the object.
  EXPECT_THAT(m_shoulders, ElementsAre(-1.1, -0.4, 0.04, 0.04, -0.4, -1.1));
  EXPECT_THAT(m_speeds, ElementsAre(1.0, 1.0, 1.0, 0.25, 0.25, 0.25));
}

TEST_F(PickTest, TriesAnotherGraspWhenTheWayIsBlocked)
{
  m_blockedMotions = 1;
  EXPECT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);
}

TEST_F(PickTest, DoesNotMoveWhenEveryWayIsBlocked)
{
  m_blockedMotions = 1000;

  const auto outcome = pick();

  EXPECT_EQ(outcome.code, ManipulationOutcome::PLAN_FAILED);
  EXPECT_EQ(outcome.arm_used, "left_arm");  // the side to look at
  EXPECT_FALSE(m_hasMoved);
}

TEST_F(PickTest, UsesTheOtherArmWhenTheNearestFindsNoWay)
{
  m_blockedArm = "arm_left";

  const auto outcome = pick();

  EXPECT_EQ(outcome.code, ManipulationOutcome::SUCCEEDED) << outcome.message;
  EXPECT_EQ(outcome.arm_used, "right_arm");
}

TEST_F(PickTest, PlansFromWhereTheArmIs)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  EXPECT_EQ(m_firstStart, std::vector<std::string>{"torso_joint"});
}

TEST_F(PickTest, OpensTheArmOnlyIfItMay)
{
  m_isDirectBlocked = true;

  EXPECT_EQ(pick().code, ManipulationOutcome::PLAN_FAILED);
  EXPECT_FALSE(m_hasMoved);
  EXPECT_EQ(pick(Arm::ANY, true).code, ManipulationOutcome::SUCCEEDED);
}

TEST_F(PickTest, SaysThatTheObjectIsOutOfReach)
{
  m_isInReach = false;

  EXPECT_EQ(pick().code, ManipulationOutcome::NO_IK);
}

TEST_F(PickTest, LeavesWhatItTook)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  const auto outcome = place();

  EXPECT_EQ(outcome.code, ManipulationOutcome::SUCCEEDED) << outcome.message;
  EXPECT_EQ(outcome.arm_used, "left_arm");
  EXPECT_TRUE(restsTheGripper());
  EXPECT_EQ(place().code, ManipulationOutcome::GRASP_FAILED);  // it holds nothing now
  EXPECT_EQ(pick(Arm::LEFT).code, ManipulationOutcome::SUCCEEDED);  // the arm is free
}

TEST_F(PickTest, CarriesTheObjectWithoutTiltingIt)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  EXPECT_EQ(goTo("navigate").code, ManipulationOutcome::SUCCEEDED);
  EXPECT_FALSE(m_hasMovedAllAtOnce);

  m_isWayFree = false;
  m_isDirectBlocked = true;  // better not to move than to look for another way
  EXPECT_EQ(goTo("carry").code, ManipulationOutcome::PLAN_FAILED);
}

TEST_F(PickTest, BringsTheArmsInWhileTheTorsoGoesUp)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);
  m_executedJoints = 0;

  EXPECT_EQ(goTo("carry").code, ManipulationOutcome::SUCCEEDED);
  EXPECT_EQ(m_executedJoints, 13U);  // the torso and six of each arm

  m_executedJoints = 0;
  m_isWayFree = false;  // first the torso, and then the arms
  EXPECT_EQ(goTo("carry").code, ManipulationOutcome::SUCCEEDED);
  EXPECT_EQ(m_executedJoints, 0U);
}

TEST(AlongTorso, TheArmsWaitForTheTorsoAndGoStraight)
{
  moveit_msgs::msg::RobotTrajectory torso;
  torso.joint_trajectory.joint_names = {"torso_joint"};
  for (const double height : {0.0, 0.1, 0.2, 0.3}) {
    auto & point = torso.joint_trajectory.points.emplace_back();
    point.positions = {height};
    point.velocities = {0.02};
  }

  const auto points = justina_manipulation::alongTorso(
    torso, {{"arm_left_1_joint", 0.0}, {"arm_left_4_joint", 1.0}, {"torso_joint", 0.0}},
    {{"arm_left_1_joint", -1.0}, {"arm_left_4_joint", 2.0}, {"torso_joint", 0.3}}, 0.1)
    .joint_trajectory.points;

  ASSERT_EQ(points.size(), 4U);
  EXPECT_NEAR(points[1].positions[0], 0.0, 1e-9);  // the torso is at 10 cm
  EXPECT_NEAR(points[1].velocities[0], 0.0, 1e-9);
  EXPECT_NEAR(points[2].positions[0], -0.5, 1e-9);
  EXPECT_NEAR(points[2].positions[1], 1.5, 1e-9);
  EXPECT_NEAR(points[2].positions[2], 0.2, 1e-9);
  EXPECT_NEAR(points[2].velocities[0], -0.15, 1e-9);
  EXPECT_NEAR(points[2].velocities[2], 0.02, 1e-9);
  EXPECT_NEAR(points[3].positions[0], -1.0, 1e-9);
  EXPECT_NEAR(points[3].velocities[0], 0.0, 1e-9);
}

TEST(AlongTorso, TheArmsGoInWhileTheTorsoGoesDown)
{
  moveit_msgs::msg::RobotTrajectory torso;
  for (const double height : {0.3, 0.25, 0.2}) {
    auto & point = torso.joint_trajectory.points.emplace_back();
    point.positions = {height};
    point.velocities = {-0.02};
  }

  const auto points = justina_manipulation::alongTorso(
    torso, {{"arm_left_1_joint", 0.0}, {"torso_joint", 0.3}},
    {{"arm_left_1_joint", 1.0}, {"torso_joint", 0.2}}, 0.0).joint_trajectory.points;

  ASSERT_EQ(points.size(), 3U);
  EXPECT_NEAR(points[0].positions[0], 0.0, 1e-9);
  EXPECT_NEAR(points[1].positions[0], 0.5, 1e-9);
  EXPECT_GT(points[1].velocities[0], 0.0);
  EXPECT_NEAR(points[2].positions[0], 1.0, 1e-9);
}

TEST_F(PickTest, EndsWithTheObjectAgainstTheBody)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  // Up, to pass over the edge. Down to the object and up again it goes with the arm.
  EXPECT_EQ(m_torsoMotions, 1);
  const std::scoped_lock lock{m_mutex};
  EXPECT_EQ(m_shoulders.back(), -1.1);  // carry
}

TEST_F(PickTest, MovesTheTorsoApartFromTheArmIfTogetherTheyTouchSomething)
{
  m_isWayFree = false;

  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  EXPECT_EQ(m_torsoMotions, 3);
}

TEST(HeightsNear, GoesDownNoMoreThanItHasTo)
{
  EXPECT_THAT(
    justina_manipulation::heightsNear(0.3), ElementsAre(0.3, 0.25, 0.2, 0.15, 0.1, 0.05, 0.0));
}

TEST_F(PickTest, KeepsTheObjectWhenThereIsNoWayToThePlace)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);
  m_hasMoved = false;

  m_isInReach = false;
  EXPECT_EQ(place().code, ManipulationOutcome::NO_IK);
  m_isInReach = true;
  m_isDirectBlocked = true;
  EXPECT_EQ(place().code, ManipulationOutcome::PLAN_FAILED);

  EXPECT_FALSE(m_hasMoved);
  EXPECT_EQ(pick(Arm::LEFT).code, ManipulationOutcome::ARM_BUSY);  // it still holds the can
}

TEST_F(PickTest, GoesInStraightUnderAnotherShelf)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  m_ceiling = 0.295;  // over the edge she goes at 0.30
  const auto outcome = place();

  EXPECT_EQ(outcome.code, ManipulationOutcome::SUCCEEDED) << outcome.message;
  EXPECT_EQ(m_executedJoints, 7U);  // the torso and the six of the arm, all at once
}

TEST_F(PickTest, DoesNotOpenTheArmToComeBackFromThePlace)
{
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);
  m_isBlockedOnceOpen = true;

  const auto outcome = place();

  EXPECT_EQ(outcome.code, ManipulationOutcome::NOT_FOLDED) << outcome.message;
  EXPECT_EQ(outcome.arm_used, "left_arm");
  EXPECT_FALSE(m_hasOpenedArm);
  EXPECT_EQ(place().code, ManipulationOutcome::GRASP_FAILED);  // it left the can
}

TEST_F(PickTest, NoticesThatTheObjectSlippedOnTheWayToThePlace)
{
  setStops({kAroundACan, kAroundACan, kAroundACan, 0.0});
  ASSERT_EQ(pick().code, ManipulationOutcome::SUCCEEDED);

  EXPECT_EQ(place().code, ManipulationOutcome::GRASP_FAILED);
}
