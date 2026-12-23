cmake_minimum_required(VERSION 3.20)
project(justina_navigation LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# Plain C++ with no ROS, so the unit tests do not need a node.
add_library(speed_limit_policy STATIC src/speed_limit_policy.cpp)
target_compile_features(speed_limit_policy PUBLIC cxx_std_20)
target_compile_options(speed_limit_policy PRIVATE ${warnings})
target_include_directories(speed_limit_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(speed_limit_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Loaded into the navigation container next to the Nav2 servers; the macro
# also builds the stand-alone executable 'stability_guard'.
add_library(stability_guard_component SHARED src/stability_guard.cpp)
target_compile_options(stability_guard_component PRIVATE ${warnings})
target_link_libraries(stability_guard_component PRIVATE
  speed_limit_policy
  nav2_ros_common::nav2_ros_common
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${justina_interfaces_TARGETS}
  ${nav2_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)
rclcpp_components_register_node(stability_guard_component
  PLUGIN "justina_navigation::StabilityGuard"
  EXECUTABLE stability_guard
)

add_library(camera_guard_component SHARED src/camera_guard.cpp)
target_compile_options(camera_guard_component PRIVATE ${warnings})
target_include_directories(camera_guard_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(camera_guard_component
  PUBLIC
    nav2_ros_common::nav2_ros_common
    rclcpp::rclcpp
    ${justina_interfaces_TARGETS}
    ${std_msgs_TARGETS}
  PRIVATE
    rclcpp_components::component
)
rclcpp_components_register_node(camera_guard_component
  PLUGIN "justina_navigation::CameraGuard"
  EXECUTABLE camera_guard
)

install(TARGETS stability_guard_component camera_guard_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/save_map.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME save_map
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_speed_limit_policy test/test_speed_limit_policy.cpp)
  target_link_libraries(test_speed_limit_policy speed_limit_policy)

  ament_add_gtest(test_camera_guard test/test_camera_guard.cpp)
  target_link_libraries(test_camera_guard camera_guard_component ${sensor_msgs_TARGETS})
endif()

ament_package()
