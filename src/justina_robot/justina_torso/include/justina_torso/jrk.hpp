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

#ifndef JUSTINA_TORSO__JRK_HPP_
#define JUSTINA_TORSO__JRK_HPP_

#include <cstdint>
#include <optional>
#include <string>

namespace justina_torso
{

/// The Pololu Jrk, the controller that moves one motor to a position, through
/// its serial port. Positions go from 0 to 4095, between the two ends set in
/// its own configuration.
/// Protocol: https://www.pololu.com/docs/0J38/4
class Jrk
{
public:
  static constexpr int kLastPosition{4095};

  /// Throws std::runtime_error if the port cannot be opened.
  explicit Jrk(const std::string & port);
  ~Jrk();

  Jrk(const Jrk &) = delete;
  Jrk & operator=(const Jrk &) = delete;

  /// Where the motor is, in the scale of the target. Nothing if there is no answer.
  [[nodiscard]] std::optional<int> readPosition();

  /// Errors since the last call, one per bit. It has no effect on the motor.
  [[nodiscard]] std::optional<int> readErrors();

  /// Let the motor run again after an error that stopped it.
  [[nodiscard]] bool clearErrors();

  /// Send the motor to a position. The Jrk does not answer to this.
  [[nodiscard]] bool setTarget(int position);

private:
  [[nodiscard]] std::optional<int> request(std::uint8_t command);

  int m_port;
};

}  // namespace justina_torso

#endif  // JUSTINA_TORSO__JRK_HPP_
