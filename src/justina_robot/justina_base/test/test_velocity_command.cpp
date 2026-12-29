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

#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>

#include "justina_base/velocity_command.hpp"

using justina_base::BaseVelocity;
using justina_base::VelocityCommand;
using justina_base::VelocityLimits;
using namespace std::chrono_literals;

namespace
{

VelocityCommand makeCommand()
{
  return VelocityCommand{VelocityLimits{0.02, 0.5}, VelocityLimits{0.07, 1.0}, 500ms};
}

}  // namespace

TEST(VelocityCommand, StaysStillUntilTheFirstCommand)
{
  EXPECT_EQ(makeCommand().at(0s), BaseVelocity{});
}

TEST(VelocityCommand, LimitsEveryAxis)
{
  auto command = makeCommand();
  command.store({2.0, -2.0, 0.01}, 10s);
  EXPECT_EQ(command.at(10s), (BaseVelocity{0.5, -0.5, 0.07}));
}

TEST(VelocityCommand, StopsWhenCommandsStopArriving)
{
  auto command = makeCommand();
  command.store({0.3, 0.0, 0.0}, 10s);
  EXPECT_EQ(command.at(10s + 500ms), (BaseVelocity{0.3, 0.0, 0.0}));
  EXPECT_EQ(command.at(10s + 501ms), BaseVelocity{});
}

TEST(VelocityCommand, StaysStillOnceForgotten)
{
  auto command = makeCommand();
  command.store({0.3, 0.0, 0.0}, 10s);
  command.clear();
  EXPECT_EQ(command.at(10s), BaseVelocity{});
}

TEST(VelocityCommand, RejectsATimeoutThatIsNotPositive)
{
  EXPECT_THROW(
    (VelocityCommand{VelocityLimits{0.0, 1.0}, VelocityLimits{0.0, 1.0}, 0s}),
    std::invalid_argument);
}
