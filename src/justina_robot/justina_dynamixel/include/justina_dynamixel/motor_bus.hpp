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

#ifndef JUSTINA_DYNAMIXEL__MOTOR_BUS_HPP_
#define JUSTINA_DYNAMIXEL__MOTOR_BUS_HPP_

#include <span>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dynamixel_sdk/dynamixel_sdk.h"

namespace justina_dynamixel
{

/// What a motor says of itself, in its own units and direction.
struct MotorState
{
  int position{0};  // ticks
  double velocity{0.0};  // rad/s
  bool torqueLost{false};  // it let go to protect itself, from load or heat
};

/// The MX-64 and MX-106 motors of one serial port, which speak Protocol 1.0.
/// All of them are read with one packet and commanded with another.
///
/// Values go in the order of the ids given to the constructor.
class MotorBus
{
public:
  /// Throws std::runtime_error if the port cannot be opened.
  MotorBus(const std::string & port, int baudRate, std::vector<std::uint8_t> ids);

  // The objects of the SDK own memory and do not know how to copy it.
  MotorBus(const MotorBus &) = delete;
  MotorBus & operator=(const MotorBus &) = delete;

  /// False, with the states as they were, unless every motor answers.
  [[nodiscard]] bool read(std::span<MotorState> states);

  /// Make the motors hold these positions with torque, and from now on turn no
  /// faster than maxSpeed (rad/s). False if one does not answer.
  [[nodiscard]] bool hold(std::span<const int> positions, double maxSpeed);

  /// Send every motor to a position. They do not answer to this.
  [[nodiscard]] bool setGoals(std::span<const int> positions);

private:
  std::vector<std::uint8_t> m_ids;
  std::unique_ptr<dynamixel::PortHandler> m_port;
  dynamixel::PacketHandler * m_packets;  // a singleton of the SDK
  dynamixel::GroupBulkRead m_reader;
  dynamixel::GroupSyncWrite m_writer;
};

}  // namespace justina_dynamixel

#endif  // JUSTINA_DYNAMIXEL__MOTOR_BUS_HPP_
