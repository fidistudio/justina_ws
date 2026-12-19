cmake_minimum_required(VERSION 3.20)
project(justina_gazebo LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

# A component, so it can share a process with other nodes; the macro also
# builds the stand-alone executable 'cmd_vel_watchdog'.
add_library(cmd_vel_watchdog_component SHARED src/cmd_vel_watchdog.cpp)
target_compile_features(cmd_vel_watchdog_component PRIVATE cxx_std_20)
target_compile_options(cmd_vel_watchdog_component PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(cmd_vel_watchdog_component PRIVATE include)
target_link_libraries(cmd_vel_watchdog_component PRIVATE
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
)
rclcpp_components_register_node(cmd_vel_watchdog_component
  PLUGIN "justina_gazebo::CmdVelWatchdog"
  EXECUTABLE cmd_vel_watchdog
)

install(TARGETS cmd_vel_watchdog_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_limits test/test_velocity_limits.cpp)
  target_include_directories(test_velocity_limits PRIVATE include)
  target_compile_features(test_velocity_limits PRIVATE cxx_std_20)
endif()

ament_package()
