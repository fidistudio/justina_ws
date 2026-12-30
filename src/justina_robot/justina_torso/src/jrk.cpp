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

#include "justina_torso/jrk.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstddef>
#include <stdexcept>

namespace justina_torso
{
namespace
{

constexpr std::uint8_t kReadScaledFeedback{0xA7};
constexpr std::uint8_t kReadErrorsHalting{0xB3};  // it also clears them
constexpr std::uint8_t kReadErrorsOccurred{0xB5};
constexpr std::uint8_t kSetTarget{0xC0};

constexpr int kTimeout{50};  // ms; an answer takes 3 ms at 9600 baud

}  // namespace

Jrk::Jrk(const std::string & port)
: m_port{open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK)}
{
  if (m_port < 0) {
    throw std::runtime_error{"cannot open " + port};
  }
  termios options{};
  tcgetattr(m_port, &options);
  cfmakeraw(&options);
  cfsetspeed(&options, B9600);
  options.c_cflag |= CLOCAL | CREAD;
  if (tcsetattr(m_port, TCSANOW, &options) != 0) {
    close(m_port);
    throw std::runtime_error{port + " is not a serial port"};
  }
}

Jrk::~Jrk()
{
  close(m_port);
}

std::optional<int> Jrk::readPosition()
{
  return request(kReadScaledFeedback);
}

std::optional<int> Jrk::readErrors()
{
  return request(kReadErrorsOccurred);
}

bool Jrk::clearErrors()
{
  return request(kReadErrorsHalting).has_value();
}

bool Jrk::setTarget(int position)
{
  const int target{std::clamp(position, 0, kLastPosition)};
  const std::uint8_t packet[]{
    static_cast<std::uint8_t>(kSetTarget | (target & 0x1F)),
    static_cast<std::uint8_t>(target >> 5)};
  return ::write(m_port, packet, sizeof(packet)) == sizeof(packet);
}

std::optional<int> Jrk::request(std::uint8_t command)
{
  tcflush(m_port, TCIFLUSH);  // an answer that came too late
  if (::write(m_port, &command, 1) != 1) {
    return std::nullopt;
  }

  std::uint8_t answer[2]{};
  std::size_t received{0};
  while (received < sizeof(answer)) {
    pollfd events{.fd = m_port, .events = POLLIN, .revents = 0};
    if (poll(&events, 1, kTimeout) <= 0) {
      return std::nullopt;
    }
    const auto count = ::read(m_port, answer + received, sizeof(answer) - received);
    if (count <= 0) {
      return std::nullopt;
    }
    received += static_cast<std::size_t>(count);
  }
  return answer[0] | (answer[1] << 8);
}

}  // namespace justina_torso
