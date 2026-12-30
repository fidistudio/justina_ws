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

#include "fake_jrk.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <stdexcept>

FakeJrk::FakeJrk()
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
  m_thread = std::jthread{[this](std::stop_token stop) {run(stop);}};
}

FakeJrk::~FakeJrk()
{
  m_thread.request_stop();
  m_thread.join();
  close(m_ownEnd);
  close(m_terminal);
}

void FakeJrk::run(std::stop_token stop)
{
  while (!stop.stop_requested()) {
    pollfd events{.fd = m_terminal, .events = POLLIN, .revents = 0};
    std::uint8_t byte{0};
    if (poll(&events, 1, 10) > 0 && ::read(m_terminal, &byte, 1) == 1 && connected) {
      handle(byte);
    }
  }
}

void FakeJrk::handle(int command)
{
  if (m_targetLow >= 0) {
    target = m_targetLow | (command << 5);
    m_targetLow = -1;
    errors &= ~kAwaitingCommand;
  } else if ((command & 0xE0) == 0xC0) {
    m_targetLow = command & 0x1F;
  } else if (command == 0xA7) {
    answer(position);
  } else if (command == 0xB5) {
    answer(errors);
  } else if (command == 0xB3) {
    const int halting{errors};
    errors &= kAwaitingCommand;
    answer(halting);
  }
  if (errors == 0) {
    position = target.load();
  }
}

void FakeJrk::answer(int value)
{
  const std::uint8_t bytes[]{
    static_cast<std::uint8_t>(value & 0xFF), static_cast<std::uint8_t>(value >> 8)};
  [[maybe_unused]] const auto written = ::write(m_terminal, bytes, sizeof(bytes));
}
