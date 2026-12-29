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

#include "justina_base/robotino_connection.hpp"

#include <rec/robotino/api2/Bumper.h>
#include <rec/robotino/api2/Com.h>
#include <rec/robotino/api2/DigitalInputArray.h>
#include <rec/robotino/api2/Odometry.h>
#include <rec/robotino/api2/OmniDrive.h>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace justina_base
{

namespace
{

namespace api = rec::robotino::api2;

// The library calls the ...Event functions from Com::processEvents(), so in
// the thread of read(): nothing here needs a lock.

class Odometry final : public api::Odometry
{
public:
  [[nodiscard]] std::optional<BaseOdometry> take() {return std::exchange(m_newest, {});}

private:
  void readingsEvent(
    double x, double y, double phi, float vx, float vy, float omega,
    unsigned int /*sequence*/) override
  {
    m_newest = BaseOdometry{x, y, phi, {vx, vy, omega}};
  }

  std::optional<BaseOdometry> m_newest;
};

class DigitalInputs final : public api::DigitalInputArray
{
public:
  [[nodiscard]] const std::vector<bool> & values() const {return m_values;}
  void clear() {m_values.clear();}

private:
  void valuesChangedEvent(const int * values, unsigned int size) override
  {
    m_values.assign(values, values + size);
  }

  std::vector<bool> m_values;
};

}  // namespace

class RobotinoConnection::Impl
{
public:
  Impl()
  {
    m_com.setAutoReconnectEnabled(true);
    m_odometry.setComId(m_com.id());
    m_digitalInputs.setComId(m_com.id());
    m_bumper.setComId(m_com.id());
    m_drive.setComId(m_com.id());
  }

  // Always over TCP. Left to choose, the library looks for a local socket when
  // the address is this computer, and from a container it never finds it.
  static constexpr bool kMultiThreadedSerialization{false};
  static constexpr bool kLocalIpc{false};
  api::Com m_com{"justina", kMultiThreadedSerialization, kLocalIpc};
  Odometry m_odometry;
  DigitalInputs m_digitalInputs;
  api::Bumper m_bumper;
  api::OmniDrive m_drive;
};

RobotinoConnection::RobotinoConnection()
: m_impl{std::make_unique<Impl>()}
{
}

RobotinoConnection::~RobotinoConnection() = default;

void RobotinoConnection::connect(const std::string & address)
{
  constexpr bool kIsBlocking{false};
  m_impl->m_com.setAddress(address.c_str());
  m_impl->m_com.connectToServer(kIsBlocking);
}

void RobotinoConnection::disconnect()
{
  m_impl->m_com.disconnectFromServer();
}

bool RobotinoConnection::isConnected() const
{
  return m_impl->m_com.isConnected();
}

BaseReadings RobotinoConnection::read()
{
  m_impl->m_com.processEvents();
  if (!isConnected()) {
    m_impl->m_digitalInputs.clear();
  }
  return {
    m_impl->m_odometry.take(), m_impl->m_digitalInputs.values(), m_impl->m_bumper.value()};
}

void RobotinoConnection::write(const BaseVelocity & velocity)
{
  m_impl->m_drive.setVelocity(
    static_cast<float>(velocity.x), static_cast<float>(velocity.y),
    static_cast<float>(velocity.yaw));
}

}  // namespace justina_base
