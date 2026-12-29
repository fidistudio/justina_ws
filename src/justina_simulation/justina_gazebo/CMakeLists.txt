cmake_minimum_required(VERSION 3.20)
project(justina_gazebo LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# Plain C++ with no ROS, so the unit tests do not need a node.
add_library(velocity_limits STATIC src/velocity_limits.cpp)
target_compile_features(velocity_limits PUBLIC cxx_std_20)
target_compile_options(velocity_limits PRIVATE ${warnings})
target_include_directories(velocity_limits PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(velocity_limits PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component, so it can share a process with other nodes; the macro also
# builds the stand-alone executable 'cmd_vel_watchdog'.
add_library(cmd_vel_watchdog_component SHARED src/cmd_vel_watchdog.cpp)
target_compile_options(cmd_vel_watchdog_component PRIVATE ${warnings})
target_link_libraries(cmd_vel_watchdog_component PRIVATE
  velocity_limits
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
install(PROGRAMS scripts/person_walker.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME person_walker
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_limits test/test_velocity_limits.cpp)
  target_link_libraries(test_velocity_limits velocity_limits)
endif()

ament_package()
