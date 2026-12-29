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

#include "fake_motors.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <numeric>
#include <stdexcept>

namespace
{

constexpr std::uint8_t kRead{0x02};
constexpr std::uint8_t kWrite{0x03};
constexpr std::uint8_t kSyncWrite{0x83};
constexpr std::uint8_t kBulkRead{0x92};

constexpr std::uint8_t kTorqueEnable{24};
constexpr std::uint8_t kGoalPosition{30};
constexpr std::uint8_t kPresentPosition{36};

std::uint8_t checksum(std::span<const std::uint8_t> bytes)
{
  return static_cast<std::uint8_t>(~std::accumulate(bytes.begin(), bytes.end(), 0));
}

}  // namespace

FakeMotors::FakeMotors(const std::map<std::uint8_t, int> & positions)
: m_terminal{posix_openpt(O_RDWR | O_NOCTTY)}
{
  if (m_terminal < 0 || grantpt(m_terminal) != 0 || unlockpt(m_terminal) != 0) {
    throw std::runtime_error{"cannot create a pseudo terminal"};
  }
  m_port = ptsname(m_terminal);
  m_ownEnd = open(m_port.c_str(), O_RDWR | O_NOCTTY);
  termios raw{};
  tcgetattr(m_ownEnd, &raw);
  cfmakeraw(&raw);
  tcsetattr(m_ownEnd, TCSANOW, &raw);

  for (const auto & [id, position] : positions) {
    m_motors[id] = {};
    set(id, kPresentPosition, position);
  }
  m_thread = std::jthread{[this](std::stop_token stop) {run(stop);}};
}

FakeMotors::~FakeMotors()
{
  m_thread.request_stop();
  m_thread.join();
  close(m_ownEnd);
  close(m_terminal);
}

int FakeMotors::get(std::uint8_t id, std::uint8_t address) const
{
  const std::scoped_lock lock{m_mutex};
  const auto & table = m_motors.at(id);
  return table[address] | (table[address + 1] << 8);
}

void FakeMotors::set(std::uint8_t id, std::uint8_t address, int value)
{
  const std::scoped_lock lock{m_mutex};
  auto & table = m_motors.at(id);
  table[address] = static_cast<std::uint8_t>(value & 0xFF);
  table[address + 1] = static_cast<std::uint8_t>(value >> 8);
}

void FakeMotors::setConnected(bool connected)
{
  const std::scoped_lock lock{m_mutex};
  m_connected = connected;
}

void FakeMotors::run(std::stop_token stop)
{
  Bytes pending;
  while (!stop.stop_requested()) {
    pollfd events{.fd = m_terminal, .events = POLLIN, .revents = 0};
    if (poll(&events, 1, 10) <= 0) {
      continue;
    }
    std::array<std::uint8_t, 256> buffer;
    const auto count = ::read(m_terminal, buffer.data(), buffer.size());
    if (count <= 0) {
      continue;
    }
    pending.insert(pending.end(), buffer.begin(), buffer.begin() + count);

    // A packet: 0xFF 0xFF id length instruction data... checksum
    while (pending.size() >= 4 && pending.size() >= pending[3] + 4U) {
      const auto size = pending[3] + 4U;
      const std::span<const std::uint8_t> packet{pending.data(), size};
      if (checksum(packet.subspan(2, size - 3)) == packet.back()) {
        const std::scoped_lock lock{m_mutex};
        if (m_connected) {
          handle(packet[2], packet[4], packet.subspan(5, size - 6));
        }
      }
      pending.erase(pending.begin(), pending.begin() + size);
    }
  }
}

void FakeMotors::handle(
  std::uint8_t id, std::uint8_t instruction, std::span<const std::uint8_t> data)
{
  switch (instruction) {
    case kRead:
      if (const auto motor = m_motors.find(id); motor != m_motors.end()) {
        answer(id, std::span{motor->second}.subspan(data[0], data[1]));
      }
      break;
    case kWrite:
      if (m_motors.contains(id)) {
        write(id, data[0], data.subspan(1));
        answer(id, {});
      }
      break;
    case kSyncWrite:  // address, length, and for each motor its id and data
      for (std::size_t i{2}; i < data.size(); i += data[1] + 1U) {
        write(data[i], data[0], data.subspan(i + 1, data[1]));
      }
      break;
    case kBulkRead:  // 0, and for each motor length, id and address
      for (std::size_t i{1}; i < data.size(); i += 3) {
        const auto motor = m_motors.find(data[i + 1]);
        if (motor == m_motors.end()) {
          break;  // each one waits for the previous one to answer
        }
        answer(motor->first, std::span{motor->second}.subspan(data[i + 2], data[i]));
      }
      break;
    default:
      break;
  }
}

void FakeMotors::write(
  std::uint8_t id, std::uint8_t address, std::span<const std::uint8_t> data)
{
  auto & table = m_motors.at(id);
  std::ranges::copy(data, table.begin() + address);
  if (table[kTorqueEnable] != 0) {
    std::copy_n(table.begin() + kGoalPosition, 2, table.begin() + kPresentPosition);
  }
}

void FakeMotors::answer(std::uint8_t id, std::span<const std::uint8_t> data)
{
  Bytes packet{0xFF, 0xFF, id, static_cast<std::uint8_t>(data.size() + 2), 0};
  packet.insert(packet.end(), data.begin(), data.end());
  packet.push_back(checksum(std::span{packet}.subspan(2)));
  [[maybe_unused]] const auto written = ::write(m_terminal, packet.data(), packet.size());
}
