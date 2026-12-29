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

#ifndef JUSTINA_BASE__ROBOTINO_CONNECTION_HPP_
#define JUSTINA_BASE__ROBOTINO_CONNECTION_HPP_

#include <memory>
#include <string>

#include "justina_base/base_connection.hpp"

namespace justina_base
{

/// The Festo Robotino, through its API2 library over TCP.
class RobotinoConnection final : public BaseConnection
{
public:
  RobotinoConnection();
  ~RobotinoConnection() override;

  void connect(const std::string & address) override;
  void disconnect() override;
  [[nodiscard]] bool isConnected() const override;
  [[nodiscard]] BaseReadings read() override;
  void write(const BaseVelocity & velocity) override;

private:
  class Impl;  // keeps the headers of Festo out of this one
  std::unique_ptr<Impl> m_impl;
};

}  // namespace justina_base

#endif  // JUSTINA_BASE__ROBOTINO_CONNECTION_HPP_
