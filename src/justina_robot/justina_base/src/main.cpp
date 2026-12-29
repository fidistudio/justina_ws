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

#include <memory>

#include "justina_base/robotino_connection.hpp"
#include "justina_base/robotino_driver.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto driver = std::make_shared<justina_base::RobotinoDriver>(
    std::make_unique<justina_base::RobotinoConnection>(), rclcpp::NodeOptions{});
  // It activates itself: launch does it only the first time, not when it starts
  // again a driver that died.
  driver->configure();
  if (driver->activate().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return 1;
  }
  rclcpp::spin(driver->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
