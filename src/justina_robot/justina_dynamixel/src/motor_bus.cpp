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

#include "justina_dynamixel/motor_bus.hpp"

#include <numbers>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace justina_dynamixel
{
namespace
{

// Control table of the MX-64 and MX-106 with Protocol 1.0.
constexpr std::uint16_t kTorqueEnable{24};
constexpr std::uint16_t kGoalPosition{30};
constexpr std::uint16_t kMovingSpeed{32};
constexpr std::uint16_t kTorqueLimit{34};
constexpr std::uint16_t kPresentPosition{36};
constexpr std::uint16_t kPresentSpeed{38};

// The three values that read() needs are together: torque limit, position, speed.
constexpr std::uint16_t kReadStart{kTorqueLimit};
constexpr std::uint16_t kReadLength{6};

constexpr std::uint16_t kFullTorque{1000};  // of 1023, as in the laboratory
constexpr int kMaxSpeedUnits{1023};
constexpr std::uint32_t kSpeedMask{0x3FF};
constexpr std::uint32_t kClockwiseBit{0x400};  // clockwise lowers the position
constexpr double kRadPerSecond{0.114 * 2.0 * std::numbers::pi / 60.0};  // of one speed unit

}  // namespace

MotorBus::MotorBus(const std::string & port, int baudRate, std::vector<std::uint8_t> ids)
: m_ids{std::move(ids)},
  m_port{dynamixel::PortHandler::getPortHandler(port.c_str())},
  m_packets{dynamixel::PacketHandler::getPacketHandler(1.0F)},
  m_reader{m_port.get(), m_packets},
  m_writer{m_port.get(), m_packets, kGoalPosition, 2}
{
  if (!m_port->setBaudRate(baudRate)) {  // it opens the port too
    throw std::runtime_error{"cannot open " + port};
  }
  std::uint8_t goal[2]{};
  for (const auto id : m_ids) {
    if (!m_reader.addParam(id, kReadStart, kReadLength) || !m_writer.addParam(id, goal)) {
      throw std::runtime_error{"two motors of " + port + " have the same id"};
    }
  }
}

bool MotorBus::read(std::span<MotorState> states)
{
  if (m_reader.txRxPacket() != COMM_SUCCESS) {
    return false;
  }
  for (std::size_t i{0}; i < m_ids.size(); ++i) {
    const auto speed = m_reader.getData(m_ids[i], kPresentSpeed, 2);
    const double velocity{(speed & kSpeedMask) * kRadPerSecond};
    states[i] = {
      .position = static_cast<int>(m_reader.getData(m_ids[i], kPresentPosition, 2)),
      .velocity = (speed & kClockwiseBit) != 0 ? -velocity : velocity,
      // A motor that protects itself sets its own limit to zero.
      .torqueLost = m_reader.getData(m_ids[i], kTorqueLimit, 2) == 0,
    };
  }
  return true;
}

bool MotorBus::hold(std::span<const int> positions, double maxSpeed)
{
  // Zero would mean as fast as it can.
  const auto speed = static_cast<std::uint16_t>(
    std::clamp(static_cast<int>(std::lround(maxSpeed / kRadPerSecond)), 1, kMaxSpeedUnits));

  const auto write = [this](std::uint8_t id, std::uint16_t address, std::uint16_t value) {
      return m_packets->write2ByteTxRx(m_port.get(), id, address, value) == COMM_SUCCESS;
    };

  for (std::size_t i{0}; i < m_ids.size(); ++i) {
    const auto id = m_ids[i];
    // The torque goes last: with it, the motor runs to whatever goal it has.
    if (!write(id, kMovingSpeed, speed) || !write(id, kTorqueLimit, kFullTorque) ||
      !write(id, kGoalPosition, static_cast<std::uint16_t>(positions[i])) ||
      m_packets->write1ByteTxRx(m_port.get(), id, kTorqueEnable, 1) != COMM_SUCCESS)
    {
      return false;
    }
  }
  return true;
}

bool MotorBus::setGoals(std::span<const int> positions)
{
  for (std::size_t i{0}; i < m_ids.size(); ++i) {
    const auto position = static_cast<std::uint16_t>(positions[i]);
    std::uint8_t goal[2]{DXL_LOBYTE(position), DXL_HIBYTE(position)};
    m_writer.changeParam(m_ids[i], goal);
  }
  return m_writer.txPacket() == COMM_SUCCESS;
}

}  // namespace justina_dynamixel
