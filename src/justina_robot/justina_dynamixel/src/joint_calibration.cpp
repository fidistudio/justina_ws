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

#include "justina_dynamixel/joint_calibration.hpp"

#include <numbers>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace justina_dynamixel
{
namespace
{

constexpr int kLastPosition{4095};
constexpr double kTicksPerRadian{2048.0 / std::numbers::pi};
constexpr double kRightAngle{1024.0};  // ticks

}  // namespace

void validate(const JointCalibration & calibration)
{
  const auto & [zero, direction, minPosition, maxPosition, sag] = calibration;
  if (direction != 1 && direction != -1) {
    throw std::invalid_argument{"direction must be 1 or -1"};
  }
  if (minPosition < 0 || maxPosition > kLastPosition || minPosition >= maxPosition) {
    throw std::invalid_argument{"min and max must be in order, between 0 and 4095"};
  }
  if (zero < minPosition || zero > maxPosition) {
    throw std::invalid_argument{"zero must be between min and max"};
  }
  if (sag < 0) {
    throw std::invalid_argument{"sag must not be negative"};
  }
}

int toPosition(const JointCalibration & calibration, double angle)
{
  const double ticks{angle * kTicksPerRadian};
  const double sag{std::clamp(ticks / kRightAngle, -1.0, 1.0) * calibration.sag};
  const double position{calibration.zero + calibration.direction * (ticks + sag)};
  return static_cast<int>(std::lround(std::clamp<double>(
           position, calibration.minPosition, calibration.maxPosition)));
}

double toAngle(const JointCalibration & calibration, int position)
{
  const double ticks{
    static_cast<double>(calibration.direction * (position - calibration.zero))};
  const double sag{
    std::clamp(ticks / (kRightAngle + calibration.sag), -1.0, 1.0) * calibration.sag};
  return (ticks - sag) / kTicksPerRadian;
}

}  // namespace justina_dynamixel
