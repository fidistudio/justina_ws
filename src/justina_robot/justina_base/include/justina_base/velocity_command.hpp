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

#ifndef JUSTINA_BASE__VELOCITY_COMMAND_HPP_
#define JUSTINA_BASE__VELOCITY_COMMAND_HPP_

#include <chrono>
#include <optional>

#include "justina_base/velocity_limits.hpp"

namespace justina_base
{

/// Velocity of the base in its own frame.
struct BaseVelocity
{
  double x{0.0};  // m/s
  double y{0.0};  // m/s
  double yaw{0.0};  // rad/s

  [[nodiscard]] bool operator==(const BaseVelocity &) const = default;
};

/// The brake of the base: the last command, within the limits, or zero once
/// it is older than the timeout. The Robotino driver and the simulated base
/// share it, so both stop in the same way.
///
/// It reads no clock: every time is a count since any fixed moment, given by
/// the caller.
class VelocityCommand
{
public:
  using Time = std::chrono::nanoseconds;

  /// Throws std::invalid_argument unless the timeout is positive.
  VelocityCommand(VelocityLimits linear, VelocityLimits angular, Time timeout);

  /// Whether a command sent this long ago is too old to be obeyed.
  [[nodiscard]] bool isTooOld(Time age) const {return age > m_timeout;}

  void store(const BaseVelocity & velocity, Time now);

  /// Forget the last command: the base stays still until the next one.
  void clear() {m_command.reset();}

  /// What the base must do now.
  [[nodiscard]] BaseVelocity at(Time now) const;

private:
  struct Command
  {
    BaseVelocity velocity;
    Time receivedAt;
  };

  VelocityLimits m_linearLimits;
  VelocityLimits m_angularLimits;
  Time m_timeout;
  std::optional<Command> m_command;
};

}  // namespace justina_base

#endif  // JUSTINA_BASE__VELOCITY_COMMAND_HPP_
