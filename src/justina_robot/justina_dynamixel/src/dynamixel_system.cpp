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

#include "justina_dynamixel/dynamixel_system.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <unordered_map>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace justina_dynamixel
{
namespace
{

using Parameters = std::unordered_map<std::string, std::string>;

constexpr int kMaxFailedReads{10};  // in a row; one alone is only noise
constexpr int kWarningPeriod{5000};  // ms

const std::string & getParameter(const Parameters & parameters, const std::string & name)
{
  const auto parameter = parameters.find(name);
  if (parameter == parameters.end()) {
    throw std::invalid_argument{"missing parameter " + name};
  }
  return parameter->second;
}

int getInt(const Parameters & parameters, const std::string & name)
{
  return hardware_interface::stoi32(getParameter(parameters, name));
}

}  // namespace

DynamixelSystem::CallbackReturn DynamixelSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  std::string reading{info_.name};
  try {
    m_port = getParameter(info_.hardware_parameters, "port");
    m_baudRate = getInt(info_.hardware_parameters, "baud_rate");
    m_maxSpeed = hardware_interface::stod(getParameter(info_.hardware_parameters, "max_speed"));
    if (m_maxSpeed <= 0.0) {
      throw std::invalid_argument{"max_speed must be positive"};
    }

    for (const auto & joint : info_.joints) {
      reading = joint.name;
      const JointCalibration calibration{
        .zero = getInt(joint.parameters, "zero"),
        .direction = getInt(joint.parameters, "direction"),
        .minPosition = getInt(joint.parameters, "min"),
        .maxPosition = getInt(joint.parameters, "max"),
        .sag = getInt(joint.parameters, "sag"),
      };
      validate(calibration);
      m_joints.push_back(
        {.name = joint.name,
          .id = hardware_interface::stoui8(getParameter(joint.parameters, "id")),
          .calibration = calibration,
          .position = nullptr, .velocity = nullptr, .command = nullptr});
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "%s: %s", reading.c_str(), error.what());
    return CallbackReturn::ERROR;
  }

  m_states.resize(m_joints.size());
  m_goals.resize(m_joints.size());
  return CallbackReturn::SUCCESS;
}

DynamixelSystem::CallbackReturn DynamixelSystem::on_configure(const rclcpp_lifecycle::State &)
{
  std::vector<std::uint8_t> ids;
  for (auto & joint : m_joints) {
    ids.push_back(joint.id);
    joint.position =
      get_state_interface_handle(joint.name + "/" + hardware_interface::HW_IF_POSITION);
    joint.velocity =
      get_state_interface_handle(joint.name + "/" + hardware_interface::HW_IF_VELOCITY);
    joint.command =
      get_command_interface_handle(joint.name + "/" + hardware_interface::HW_IF_POSITION);
  }

  try {
    m_bus.emplace(m_port, m_baudRate, ids);
  } catch (const std::runtime_error & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.what());
    return CallbackReturn::FAILURE;
  }
  if (!m_bus->read(m_states)) {
    RCLCPP_ERROR(get_logger(), "Not every motor of %s answers", m_port.c_str());
    m_bus.reset();
    return CallbackReturn::FAILURE;
  }
  m_failedReads = 0;
  publishStates();
  return CallbackReturn::SUCCESS;
}

DynamixelSystem::CallbackReturn DynamixelSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!m_bus->read(m_states)) {
    RCLCPP_ERROR(get_logger(), "The motors of %s do not answer", m_port.c_str());
    return CallbackReturn::FAILURE;
  }
  std::ranges::transform(m_states, m_goals.begin(), &MotorState::position);
  if (!m_bus->hold(m_goals, m_maxSpeed)) {
    RCLCPP_ERROR(get_logger(), "A motor of %s did not take its torque", m_port.c_str());
    return CallbackReturn::FAILURE;
  }

  publishStates();
  for (std::size_t i{0}; i < m_joints.size(); ++i) {
    set_command(m_joints[i].command, toAngle(m_joints[i].calibration, m_goals[i]), true);
  }
  return CallbackReturn::SUCCESS;
}

DynamixelSystem::CallbackReturn DynamixelSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  m_bus.reset();
  return CallbackReturn::SUCCESS;
}

DynamixelSystem::CallbackReturn DynamixelSystem::on_error(const rclcpp_lifecycle::State &)
{
  m_bus.reset();
  return CallbackReturn::SUCCESS;  // back to unconfigured, ready to try again
}

hardware_interface::return_type DynamixelSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!m_bus->read(m_states)) {
    if (++m_failedReads < kMaxFailedReads) {
      return hardware_interface::return_type::OK;
    }
    RCLCPP_ERROR(get_logger(), "The motors of %s stopped answering", m_port.c_str());
    return hardware_interface::return_type::ERROR;
  }
  m_failedReads = 0;
  publishStates();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DynamixelSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i{0}; i < m_joints.size(); ++i) {
    double angle{0.0};
    get_command(m_joints[i].command, angle, true);
    m_goals[i] = toPosition(m_joints[i].calibration, angle);
  }
  // A goal that is lost now is sent again in the next cycle.
  if (!m_bus->setGoals(m_goals)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriod, "Cannot write to %s", m_port.c_str());
  }
  return hardware_interface::return_type::OK;
}

void DynamixelSystem::publishStates()
{
  for (std::size_t i{0}; i < m_joints.size(); ++i) {
    const auto & joint = m_joints[i];
    const auto & state = m_states[i];
    set_state(joint.position, toAngle(joint.calibration, state.position), true);
    set_state(joint.velocity, joint.calibration.direction * state.velocity, true);
    if (state.torqueLost) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarningPeriod,
        "%s has no torque: its motor protects itself from load or heat", joint.name.c_str());
    }
  }
}

}  // namespace justina_dynamixel

PLUGINLIB_EXPORT_CLASS(
  justina_dynamixel::DynamixelSystem, hardware_interface::SystemInterface)
