cmake_minimum_required(VERSION 3.20)
project(justina_gaze LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# Where to look: the geometry of the head and one TargetSource per mode. It
# needs messages and TF but no node, so the unit tests link only this.
add_library(gaze_targets STATIC
  src/head_geometry.cpp
  src/target_source.cpp
)
target_compile_features(gaze_targets PUBLIC cxx_std_20)
target_compile_options(gaze_targets PRIVATE ${warnings})
set_target_properties(gaze_targets PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(gaze_targets PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(gaze_targets PUBLIC
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${justina_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
)

# The node as a component; the macro also builds the executable 'gaze'.
add_library(gaze_component SHARED
  src/gaze_server.cpp
  src/head_commander.cpp
)
target_compile_options(gaze_component PRIVATE ${warnings})
target_link_libraries(gaze_component PUBLIC
  gaze_targets
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
)
target_link_libraries(gaze_component PRIVATE rclcpp_components::component)
rclcpp_components_register_node(gaze_component
  PLUGIN "justina_gaze::GazeServer"
  EXECUTABLE gaze
)

install(TARGETS gaze_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_head_geometry test/test_head_geometry.cpp)
  target_link_libraries(test_head_geometry gaze_targets)

  ament_add_gtest(test_target_source test/test_target_source.cpp)
  target_link_libraries(test_target_source gaze_targets)

  ament_add_gtest(test_gaze_server test/test_gaze_server.cpp)
  target_link_libraries(test_gaze_server gaze_component)
endif()

ament_package()
