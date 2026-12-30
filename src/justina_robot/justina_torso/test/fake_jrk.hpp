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

#ifndef FAKE_JRK_HPP_
#define FAKE_JRK_HPP_

#include <atomic>
#include <string>
#include <thread>

/// A Pololu Jrk at the other end of a pseudo terminal. It is at its target at
/// once, unless an error stops its motor.
class FakeJrk
{
public:
  static constexpr int kAwaitingCommand{0x1};
  static constexpr int kMaxCurrent{0x40};

  FakeJrk();
  ~FakeJrk();

  FakeJrk(const FakeJrk &) = delete;
  FakeJrk & operator=(const FakeJrk &) = delete;

  /// Name of the port to open.
  [[nodiscard]] const std::string & port() const {return m_port;}

  // Public because a test sets and checks them at will.
  std::atomic<int> position{1000};
  std::atomic<int> target{0};
  std::atomic<int> errors{kAwaitingCommand};  // the ones that stop the motor
  std::atomic<bool> connected{true};

private:
  void run(std::stop_token stop);
  void handle(int command);
  void answer(int value);

  int m_terminal{-1};
  int m_ownEnd{-1};  // keeps the port open while the driver has it closed
  int m_targetLow{-1};  // the first byte of a target, until the second one comes
  std::string m_port;
  std::jthread m_thread;
};

#endif  // FAKE_JRK_HPP_
