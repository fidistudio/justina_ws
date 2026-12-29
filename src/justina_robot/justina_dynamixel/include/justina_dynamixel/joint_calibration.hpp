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

#ifndef JUSTINA_DYNAMIXEL__JOINT_CALIBRATION_HPP_
#define JUSTINA_DYNAMIXEL__JOINT_CALIBRATION_HPP_

namespace justina_dynamixel
{

/// How the position of one motor becomes the angle of its joint. Positions are
/// the ones of the MX motors: 4096 ticks per turn.
struct JointCalibration
{
  int zero{2048};  // position of the motor with the joint at 0 rad
  int direction{1};  // 1, or -1 if the motor turns the other way
  int minPosition{0};  // the motor is never sent out of these two
  int maxPosition{4095};
  int sag{0};  // ticks the joint falls because of its weight, at 90 degrees
};

/// Throws std::invalid_argument if the values make no sense.
void validate(const JointCalibration & calibration);

/// Position to send to the motor, within its limits, so the joint reaches an
/// angle. It aims further from zero by what the joint sags: nothing at 0 rad,
/// growing in proportion to the angle up to 90 degrees.
[[nodiscard]] int toPosition(const JointCalibration & calibration, double angle);

/// Angle of the joint, in rad, from the position of its motor: the inverse of
/// toPosition.
[[nodiscard]] double toAngle(const JointCalibration & calibration, int position);

}  // namespace justina_dynamixel

#endif  // JUSTINA_DYNAMIXEL__JOINT_CALIBRATION_HPP_
