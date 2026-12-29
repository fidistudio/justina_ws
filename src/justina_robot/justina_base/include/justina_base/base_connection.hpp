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

#ifndef JUSTINA_BASE__BASE_CONNECTION_HPP_
#define JUSTINA_BASE__BASE_CONNECTION_HPP_

#include <optional>
#include <string>
#include <vector>

#include "justina_base/velocity_command.hpp"

namespace justina_base
{

/// Where the wheels say that the base is, since it was turned on.
struct BaseOdometry
{
  double x{0.0};  // m
  double y{0.0};  // m
  double yaw{0.0};  // rad
  BaseVelocity velocity;
};

/// What the base has told since the last time it was asked.
struct BaseReadings
{
  std::optional<BaseOdometry> odometry;  // only when there is a new one
  std::vector<bool> digitalInputs;  // empty until the base sends them
  bool hasContact{false};  // of the bumper
};

/// The link with a base. RobotinoConnection is the real one; the tests have
/// their own.
class BaseConnection
{
public:
  BaseConnection() = default;
  virtual ~BaseConnection() = default;
  BaseConnection(const BaseConnection &) = delete;
  BaseConnection & operator=(const BaseConnection &) = delete;
  BaseConnection(BaseConnection &&) = delete;
  BaseConnection & operator=(BaseConnection &&) = delete;

  /// Start connecting and return at once; it keeps trying until disconnect().
  virtual void connect(const std::string & address) = 0;
  virtual void disconnect() = 0;
  [[nodiscard]] virtual bool isConnected() const = 0;

  /// Take what has arrived. Never waits for the base.
  [[nodiscard]] virtual BaseReadings read() = 0;
  virtual void write(const BaseVelocity & velocity) = 0;
};

}  // namespace justina_base

#endif  // JUSTINA_BASE__BASE_CONNECTION_HPP_
