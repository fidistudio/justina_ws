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

#ifndef JUSTINA_DYNAMIXEL__DYNAMIXEL_SYSTEM_HPP_
#define JUSTINA_DYNAMIXEL__DYNAMIXEL_SYSTEM_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "justina_dynamixel/joint_calibration.hpp"
#include "justina_dynamixel/motor_bus.hpp"

namespace justina_dynamixel
{

/// ros2_control hardware for the joints moved by the MX motors of one serial
/// port. Each joint takes a position and reports its position and velocity.
///
/// - It never moves on its own: when activated, the joints hold where they are.
/// - It never lets go: the motors keep their torque when it is deactivated or
///   dies, because otherwise the arms would fall.
/// - If the motors stop answering it goes to error, which stops the controllers
///   of its joints. Once they answer, configure and activate it again.
class DynamixelSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previousState) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previousState) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previousState) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previousState) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Joint
  {
    std::string name;
    std::uint8_t id;
    JointCalibration calibration;
    hardware_interface::StateInterface::SharedPtr position;
    hardware_interface::StateInterface::SharedPtr velocity;
    hardware_interface::CommandInterface::SharedPtr command;
  };

  /// Copy what the motors said into the state interfaces.
  void publishStates();

  std::string m_port;
  int m_baudRate{0};
  double m_maxSpeed{0.0};  // rad/s
  std::vector<Joint> m_joints;

  std::optional<MotorBus> m_bus;  // while configured
  std::vector<MotorState> m_states;
  std::vector<int> m_goals;
  int m_failedReads{0};
};

}  // namespace justina_dynamixel

#endif  // JUSTINA_DYNAMIXEL__DYNAMIXEL_SYSTEM_HPP_
