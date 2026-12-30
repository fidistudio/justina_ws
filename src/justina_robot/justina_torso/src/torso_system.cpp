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

#include "justina_torso/torso_system.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace justina_torso
{
namespace
{

constexpr int kMaxFailedReads{5};  // in a row; one alone is only noise
constexpr int kWarningPeriod{5000};  // ms
constexpr int kAwaitingCommand{0x1};  // normal until the first target

}  // namespace

TorsoSystem::CallbackReturn TorsoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    if (info_.joints.size() != 1) {
      throw std::invalid_argument{"it must have one joint"};
    }
    m_port = info_.hardware_parameters.at("port");
    m_bottom = hardware_interface::stod(info_.hardware_parameters.at("bottom"));
    m_top = hardware_interface::stod(info_.hardware_parameters.at("top"));
    if (m_bottom >= m_top) {
      throw std::invalid_argument{"bottom must be below top"};
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Wrong parameters: %s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

TorsoSystem::CallbackReturn TorsoSystem::on_configure(const rclcpp_lifecycle::State &)
{
  const auto & joint = info_.joints.front().name;
  m_position = get_state_interface_handle(joint + "/" + hardware_interface::HW_IF_POSITION);
  m_velocity = get_state_interface_handle(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  m_command = get_command_interface_handle(joint + "/" + hardware_interface::HW_IF_POSITION);

  try {
    m_jrk.emplace(m_port);
  } catch (const std::runtime_error & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.what());
    return CallbackReturn::FAILURE;
  }
  const auto position = m_jrk->readPosition();
  if (!position) {
    RCLCPP_ERROR(get_logger(), "The Jrk of %s does not answer", m_port.c_str());
    m_jrk.reset();
    return CallbackReturn::FAILURE;
  }
  m_failedReads = 0;
  m_height = toHeight(*position);
  set_state(m_position, m_height, true);
  set_state(m_velocity, 0.0, true);
  return CallbackReturn::SUCCESS;
}

TorsoSystem::CallbackReturn TorsoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  const auto position = m_jrk->readPosition();
  // The target goes first: without errors, the motor runs to the one it has.
  if (!position || !m_jrk->setTarget(*position) || !m_jrk->clearErrors()) {
    RCLCPP_ERROR(get_logger(), "The Jrk of %s does not answer", m_port.c_str());
    return CallbackReturn::FAILURE;
  }
  m_height = toHeight(*position);
  set_state(m_position, m_height, true);
  set_state(m_velocity, 0.0, true);
  set_command(m_command, m_height, true);
  return CallbackReturn::SUCCESS;
}

TorsoSystem::CallbackReturn TorsoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  m_jrk.reset();
  return CallbackReturn::SUCCESS;
}

TorsoSystem::CallbackReturn TorsoSystem::on_error(const rclcpp_lifecycle::State &)
{
  m_jrk.reset();
  return CallbackReturn::SUCCESS;  // back to unconfigured, ready to try again
}

hardware_interface::return_type TorsoSystem::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  const auto position = m_jrk->readPosition();
  if (!position) {
    if (++m_failedReads < kMaxFailedReads) {
      return hardware_interface::return_type::OK;
    }
    RCLCPP_ERROR(get_logger(), "The Jrk of %s stopped answering", m_port.c_str());
    return hardware_interface::return_type::ERROR;
  }
  m_failedReads = 0;

  const double height{toHeight(*position)};
  if (period.seconds() > 0.0) {
    set_state(m_velocity, (height - m_height) / period.seconds(), true);
  }
  m_height = height;
  set_state(m_position, m_height, true);

  if (const int errors{m_jrk->readErrors().value_or(0) & ~kAwaitingCommand}; errors != 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriod,
      "The Jrk reports errors 0x%04X (see section 4.f of its guide)", errors);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TorsoSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  double height{m_height};
  get_command(m_command, height, true);
  // A target that is lost now is sent again in the next cycle.
  if (!m_jrk->setTarget(toPosition(height))) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriod, "Cannot write to %s", m_port.c_str());
  }
  return hardware_interface::return_type::OK;
}

double TorsoSystem::toHeight(int position) const
{
  return std::lerp(m_bottom, m_top, static_cast<double>(position) / Jrk::kLastPosition);
}

int TorsoSystem::toPosition(double height) const
{
  const double fraction{std::clamp((height - m_bottom) / (m_top - m_bottom), 0.0, 1.0)};
  return static_cast<int>(std::lround(fraction * Jrk::kLastPosition));
}

}  // namespace justina_torso

PLUGINLIB_EXPORT_CLASS(justina_torso::TorsoSystem, hardware_interface::SystemInterface)
