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
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "fake_motors.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "justina_dynamixel/dynamixel_system.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

using hardware_interface::return_type;
using lifecycle_msgs::msg::State;

namespace
{

constexpr std::uint8_t kShoulder{0};
constexpr std::uint8_t kElbow{5};

constexpr std::uint8_t kTorqueEnable{24};
constexpr std::uint8_t kGoalPosition{30};
constexpr std::uint8_t kMovingSpeed{32};
constexpr std::uint8_t kTorqueLimit{34};
constexpr std::uint8_t kPresentPosition{36};
constexpr std::uint8_t kPresentSpeed{38};

constexpr double kTolerance{0.002};  // rad, about one tick

std::string joint(const std::string & name, const std::string & parameters)
{
  return "<joint name=\"" + name + "\"><command_interface name=\"position\"/>"
         "<state_interface name=\"position\"/><state_interface name=\"velocity\"/>" +
         parameters + "</joint>";
}

std::string parameter(const std::string & name, const std::string & value)
{
  return "<param name=\"" + name + "\">" + value + "</param>";
}

/// The two joints with their component, as the xacro writes them.
std::string makeUrdf(const std::string & port, const std::string & elbowDirection)
{
  const std::string limit{"<limit lower=\"-1.57\" upper=\"1.57\" effort=\"1\" velocity=\"1\"/>"};
  return "<robot name=\"arm\"><link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>"
         "<joint name=\"shoulder\" type=\"revolute\"><parent link=\"a\"/><child link=\"b\"/>" +
         limit + "</joint>"
         "<joint name=\"elbow\" type=\"revolute\"><parent link=\"b\"/><child link=\"c\"/>" +
         limit + "</joint>"
         "<ros2_control name=\"arm\" type=\"system\"><hardware>"
         "<plugin>justina_dynamixel/DynamixelSystem</plugin>" +
         parameter("port", port) + parameter("baud_rate", "1000000") +
         parameter("max_speed", "0.6") + "</hardware>" +
         joint(
    "shoulder", parameter("id", "0") + parameter("zero", "2000") + parameter("direction", "-1") +
    parameter("min", "900") + parameter("max", "3100") + parameter("sag", "100")) +
         joint(
    "elbow", parameter("id", "5") + parameter("zero", "2100") +
    parameter("direction", elbowDirection) + parameter("min", "1000") +
    parameter("max", "3200") + parameter("sag", "0")) +
         "</ros2_control></robot>";
}

}  // namespace

/// The component driven as controller_manager does, with fake motors.
class DynamixelSystemTest : public testing::Test
{
protected:
  std::uint8_t initialize(const std::string & port, const std::string & elbowDirection = "1")
  {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info =
      hardware_interface::parse_control_resources_from_urdf(makeUrdf(port, elbowDirection)).at(0);
    params.logger = rclcpp::get_logger("test");
    params.clock = std::make_shared<rclcpp::Clock>();
    const auto state = m_system.initialize(params).id();
    if (state == State::PRIMARY_STATE_UNCONFIGURED) {
      m_states = m_system.export_state_interfaces();
      m_commands = m_system.export_command_interfaces();
    }
    return state;
  }

  void start()
  {
    ASSERT_EQ(initialize(m_motors.port()), State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(m_system.activate().id(), State::PRIMARY_STATE_ACTIVE);
  }

  return_type read() {return m_system.read(rclcpp::Time{}, rclcpp::Duration{0, 0});}
  return_type write() {return m_system.write(rclcpp::Time{}, rclcpp::Duration{0, 0});}

  double state(const std::string & name) const {return find(m_states, name);}
  double command(const std::string & name) const {return find(m_commands, name);}

  void setCommand(const std::string & name, double value)
  {
    for (const auto & command : m_commands) {
      if (command->get_name() == name) {
        ASSERT_TRUE(command->set_value(value, true));
      }
    }
  }

  /// The motors do not answer to a goal, so give it time to arrive.
  bool reaches(std::uint8_t id, int position)
  {
    for (int i{0}; i < 200 && m_motors.get(id, kPresentPosition) != position; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
    return m_motors.get(id, kPresentPosition) == position;
  }

  FakeMotors m_motors{{{kShoulder, 2200}, {kElbow, 2300}}};
  hardware_interface::HardwareComponent m_system{
    std::make_unique<justina_dynamixel::DynamixelSystem>()};

private:
  template<typename Interfaces>
  static double find(const Interfaces & interfaces, const std::string & name)
  {
    for (const auto & interface : interfaces) {
      if (interface->get_name() == name) {
        return interface->template get_optional<double>().value();
      }
    }
    throw std::out_of_range{name};
  }

  std::vector<hardware_interface::StateInterface::ConstSharedPtr> m_states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> m_commands;
};

TEST_F(DynamixelSystemTest, configureOnlyLooks)
{
  ASSERT_EQ(initialize(m_motors.port()), State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);

  EXPECT_NEAR(state("elbow/position"), 200 * 3.14159 / 2048, kTolerance);
  EXPECT_EQ(m_motors.get(kShoulder, kTorqueEnable), 0);
  EXPECT_EQ(m_motors.get(kElbow, kTorqueEnable), 0);
}

TEST_F(DynamixelSystemTest, activationMovesNothing)
{
  start();
  EXPECT_EQ(m_motors.get(kShoulder, kPresentPosition), 2200);
  EXPECT_EQ(m_motors.get(kElbow, kPresentPosition), 2300);
  EXPECT_EQ(m_motors.get(kShoulder, kTorqueEnable), 1);
  EXPECT_EQ(m_motors.get(kShoulder, kMovingSpeed), 50);
  EXPECT_EQ(m_motors.get(kShoulder, kTorqueLimit), 1000);
  EXPECT_DOUBLE_EQ(command("shoulder/position"), state("shoulder/position"));

  // Nor do the first cycles, before any controller has a goal.
  for (int i{0}; i < 5; ++i) {
    ASSERT_EQ(read(), return_type::OK);
    ASSERT_EQ(write(), return_type::OK);
  }
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_EQ(m_motors.get(kShoulder, kGoalPosition), 2200);
  EXPECT_EQ(m_motors.get(kElbow, kGoalPosition), 2300);
}

TEST_F(DynamixelSystemTest, reachesTheCommand)
{
  start();
  setCommand("shoulder/position", -0.785398);
  setCommand("elbow/position", 0.785398);
  ASSERT_EQ(write(), return_type::OK);
  EXPECT_TRUE(reaches(kShoulder, 2000 + 512 + 50));  // with what it sags
  EXPECT_TRUE(reaches(kElbow, 2100 + 512));

  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state("shoulder/position"), -0.785398, kTolerance);
  EXPECT_NEAR(state("elbow/position"), 0.785398, kTolerance);
}

TEST_F(DynamixelSystemTest, velocityFollowsTheDirectionOfTheJoint)
{
  start();
  m_motors.set(kShoulder, kPresentSpeed, 100);
  m_motors.set(kElbow, kPresentSpeed, 0x400 | 100);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state("shoulder/velocity"), -1.194, 0.001);
  EXPECT_NEAR(state("elbow/velocity"), -1.194, 0.001);
}

TEST_F(DynamixelSystemTest, deactivationKeepsTheTorque)
{
  start();
  ASSERT_EQ(m_system.deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_system.cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(m_motors.get(kShoulder, kTorqueEnable), 1);
  EXPECT_EQ(m_motors.get(kShoulder, kPresentPosition), 2200);
}

TEST_F(DynamixelSystemTest, forgivesALostPacketButNotALostCable)
{
  start();
  const double before{state("elbow/position")};
  m_motors.setConnected(false);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(state("elbow/position"), before);

  m_motors.setConnected(true);
  EXPECT_EQ(read(), return_type::OK);

  m_motors.setConnected(false);
  for (int i{0}; i < 9; ++i) {
    ASSERT_EQ(read(), return_type::OK);
  }
  EXPECT_EQ(read(), return_type::ERROR);
  EXPECT_EQ(m_system.get_lifecycle_id(), State::PRIMARY_STATE_UNCONFIGURED);

  // Somebody moved the elbow meanwhile: it stays where they left it.
  m_motors.setConnected(true);
  m_motors.set(kElbow, kPresentPosition, 2500);
  ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_system.activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(m_motors.get(kElbow, kPresentPosition), 2500);
}

TEST_F(DynamixelSystemTest, doesNotStartWithoutItsMotors)
{
  m_motors.setConnected(false);
  ASSERT_EQ(initialize(m_motors.port()), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(m_system.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(DynamixelSystemTest, doesNotStartWithoutItsPort)
{
  ASSERT_EQ(initialize("/dev/there_is_no_arm"), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(m_system.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(DynamixelSystemTest, rejectsAWrongCalibration)
{
  EXPECT_EQ(initialize(m_motors.port(), "2"), State::PRIMARY_STATE_FINALIZED);
}
