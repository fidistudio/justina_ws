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

#ifndef JUSTINA_TORSO__TORSO_SYSTEM_HPP_
#define JUSTINA_TORSO__TORSO_SYSTEM_HPP_

#include <optional>
#include <string>

#include "hardware_interface/system_interface.hpp"
#include "justina_torso/jrk.hpp"

namespace justina_torso
{

/// ros2_control hardware for the torso, one joint moved by a Pololu Jrk. It
/// takes a position and reports the position and the velocity.
///
/// - It never moves on its own: when activated, the torso stays where it is.
/// - The Jrk holds the last target when this is deactivated or dies.
/// - If the Jrk stops answering it goes to error, which stops the controller of
///   the torso. Once it answers, configure and activate it again.
class TorsoSystem : public hardware_interface::SystemInterface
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
  [[nodiscard]] double toHeight(int position) const;
  [[nodiscard]] int toPosition(double height) const;

  std::string m_port;
  double m_bottom{0.0};  // m, with the Jrk at 0
  double m_top{0.0};  // m, with the Jrk at its last position

  hardware_interface::StateInterface::SharedPtr m_position;
  hardware_interface::StateInterface::SharedPtr m_velocity;
  hardware_interface::CommandInterface::SharedPtr m_command;

  std::optional<Jrk> m_jrk;  // while configured
  double m_height{0.0};  // m, the last one read
  int m_failedReads{0};
};

}  // namespace justina_torso

#endif  // JUSTINA_TORSO__TORSO_SYSTEM_HPP_
