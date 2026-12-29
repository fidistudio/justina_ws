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

#ifndef FAKE_MOTORS_HPP_
#define FAKE_MOTORS_HPP_

#include <span>
#include <array>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

/// MX motors at the other end of a pseudo terminal. They speak Protocol 1.0, so
/// the driver under test uses the real library and a port like the real one.
/// With torque, a motor is at its goal at once.
class FakeMotors
{
public:
  /// Every motor starts at a position, with no torque and its goal at 0.
  explicit FakeMotors(const std::map<std::uint8_t, int> & positions);
  ~FakeMotors();

  FakeMotors(const FakeMotors &) = delete;
  FakeMotors & operator=(const FakeMotors &) = delete;

  /// Name of the port to open.
  [[nodiscard]] const std::string & port() const {return m_port;}

  [[nodiscard]] int get(std::uint8_t id, std::uint8_t address) const;
  void set(std::uint8_t id, std::uint8_t address, int value);

  /// Stop answering, as with the cable unplugged, or answer again.
  void setConnected(bool connected);

private:
  using Bytes = std::vector<std::uint8_t>;
  using Table = std::array<std::uint8_t, 74>;

  void run(std::stop_token stop);
  void handle(std::uint8_t id, std::uint8_t instruction, std::span<const std::uint8_t> data);
  void write(std::uint8_t id, std::uint8_t address, std::span<const std::uint8_t> data);
  void answer(std::uint8_t id, std::span<const std::uint8_t> data);

  int m_terminal{-1};
  int m_ownEnd{-1};  // keeps the port open while the driver has it closed
  std::string m_port;
  mutable std::mutex m_mutex;  // guards what follows
  bool m_connected{true};
  std::map<std::uint8_t, Table> m_motors;
  std::jthread m_thread;
};

#endif  // FAKE_MOTORS_HPP_
