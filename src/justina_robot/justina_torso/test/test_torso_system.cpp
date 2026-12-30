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

#include "fake_jrk.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "justina_torso/torso_system.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

using hardware_interface::return_type;
using lifecycle_msgs::msg::State;

namespace
{

constexpr double kTolerance{1e-4};  // m, about one position of the Jrk

/// The torso, 0.4095 m high so that each position of the Jrk is 0.1 mm.
std::string makeUrdf(const std::string & port, const std::string & top)
{
  return "<robot name=\"torso\"><link name=\"a\"/><link name=\"b\"/>"
         "<joint name=\"torso\" type=\"prismatic\"><parent link=\"a\"/><child link=\"b\"/>"
         "<limit lower=\"0\" upper=\"0.4\" effort=\"1\" velocity=\"1\"/></joint>"
         "<ros2_control name=\"torso\" type=\"system\"><hardware>"
         "<plugin>justina_torso/TorsoSystem</plugin>"
         "<param name=\"port\">" + port + "</param>"
         "<param name=\"bottom\">0.0</param><param name=\"top\">" + top + "</param></hardware>"
         "<joint name=\"torso\"><command_interface name=\"position\"/>"
         "<state_interface name=\"position\"/><state_interface name=\"velocity\"/></joint>"
         "</ros2_control></robot>";
}

}  // namespace

/// The component driven as controller_manager does, with a fake Jrk.
class TorsoSystemTest : public testing::Test
{
protected:
  std::uint8_t initialize(const std::string & port, const std::string & top = "0.4095")
  {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info =
      hardware_interface::parse_control_resources_from_urdf(makeUrdf(port, top)).at(0);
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
    ASSERT_EQ(initialize(m_jrk.port()), State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(m_system.activate().id(), State::PRIMARY_STATE_ACTIVE);
  }

  return_type read()
  {
    return m_system.read(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.05));
  }
  return_type write()
  {
    return m_system.write(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.05));
  }

  double state(const std::string & name) const
  {
    for (const auto & interface : m_states) {
      if (interface->get_name() == name) {
        return interface->get_optional<double>().value();
      }
    }
    throw std::out_of_range{name};
  }

  hardware_interface::CommandInterface & command() {return *m_commands.front();}

  /// The Jrk does not answer to a target, so give it time to arrive.
  bool reaches(int position)
  {
    for (int i{0}; i < 200 && m_jrk.position != position; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
    return m_jrk.position == position;
  }

  FakeJrk m_jrk;
  hardware_interface::HardwareComponent m_system{std::make_unique<justina_torso::TorsoSystem>()};

private:
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> m_states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> m_commands;
};

TEST_F(TorsoSystemTest, configureOnlyLooks)
{
  ASSERT_EQ(initialize(m_jrk.port()), State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_NEAR(state("torso/position"), 0.1, kTolerance);
  EXPECT_EQ(m_jrk.errors, FakeJrk::kAwaitingCommand);  // no target yet
}

TEST_F(TorsoSystemTest, activationMovesNothing)
{
  m_jrk.errors = FakeJrk::kAwaitingCommand | FakeJrk::kMaxCurrent;  // from before
  start();
  EXPECT_EQ(m_jrk.errors, 0);
  EXPECT_EQ(m_jrk.position, 1000);

  for (int i{0}; i < 5; ++i) {
    ASSERT_EQ(write(), return_type::OK);
    ASSERT_EQ(read(), return_type::OK);
  }
  EXPECT_EQ(m_jrk.target, 1000);
  EXPECT_NEAR(state("torso/velocity"), 0.0, kTolerance);
}

TEST_F(TorsoSystemTest, reachesTheCommand)
{
  start();
  ASSERT_TRUE(command().set_value(0.3229, true));
  ASSERT_EQ(write(), return_type::OK);
  EXPECT_TRUE(reaches(3229));

  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state("torso/position"), 0.3229, kTolerance);
  EXPECT_NEAR(state("torso/velocity"), 0.2229 / 0.05, 0.01);
}

TEST_F(TorsoSystemTest, staysBetweenTheEnds)
{
  start();
  ASSERT_TRUE(command().set_value(-0.005, true));
  ASSERT_EQ(write(), return_type::OK);
  EXPECT_TRUE(reaches(0));
  ASSERT_TRUE(command().set_value(9.0, true));
  ASSERT_EQ(write(), return_type::OK);
  EXPECT_TRUE(reaches(4095));
}

TEST_F(TorsoSystemTest, errorsOfTheJrkAreNotClearedAlone)
{
  start();
  m_jrk.errors = FakeJrk::kMaxCurrent;
  ASSERT_TRUE(command().set_value(0.2, true));
  ASSERT_EQ(write(), return_type::OK);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_EQ(m_jrk.errors, FakeJrk::kMaxCurrent);
  EXPECT_EQ(m_jrk.position, 1000);
}

TEST_F(TorsoSystemTest, forgivesALostAnswerButNotALostCable)
{
  start();
  m_jrk.connected = false;
  EXPECT_EQ(read(), return_type::OK);
  m_jrk.connected = true;
  EXPECT_EQ(read(), return_type::OK);

  m_jrk.connected = false;
  for (int i{0}; i < 4; ++i) {
    ASSERT_EQ(read(), return_type::OK);
  }
  EXPECT_EQ(read(), return_type::ERROR);
  EXPECT_EQ(m_system.get_lifecycle_id(), State::PRIMARY_STATE_UNCONFIGURED);

  m_jrk.connected = true;
  ASSERT_EQ(m_system.configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(m_system.activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(m_jrk.position, 1000);
}

TEST_F(TorsoSystemTest, doesNotStartWithoutItsJrk)
{
  m_jrk.connected = false;
  ASSERT_EQ(initialize(m_jrk.port()), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(m_system.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(TorsoSystemTest, doesNotStartWithoutItsPort)
{
  ASSERT_EQ(initialize("/dev/there_is_no_torso"), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(m_system.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(TorsoSystemTest, rejectsWrongEnds)
{
  EXPECT_EQ(initialize(m_jrk.port(), "-0.1"), State::PRIMARY_STATE_FINALIZED);
}
