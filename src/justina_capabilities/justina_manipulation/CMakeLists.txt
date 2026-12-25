cmake_minimum_required(VERSION 3.20)
project(justina_manipulation LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml-cpp REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The node as a component; the macro also builds the executable 'manipulation'.
add_library(manipulation_component SHARED
  src/arm_controller.cpp
  src/manipulation_server.cpp
  src/named_poses.cpp
)
target_compile_features(manipulation_component PUBLIC cxx_std_20)
target_compile_options(manipulation_component PRIVATE ${warnings})
target_include_directories(manipulation_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(manipulation_component PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
  ${justina_interfaces_TARGETS}
  ${moveit_msgs_TARGETS}
)
target_link_libraries(manipulation_component PRIVATE
  rclcpp_components::component
  yaml-cpp::yaml-cpp
)
rclcpp_components_register_node(manipulation_component
  PLUGIN "justina_manipulation::ManipulationServer"
  EXECUTABLE manipulation
  EXECUTOR MultiThreadedExecutor
)

install(TARGETS manipulation_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(justina_bringup REQUIRED)
  set(poses_file "${justina_bringup_DIR}/../config/poses.yaml")

  ament_add_gtest(test_named_poses test/test_named_poses.cpp)
  target_link_libraries(test_named_poses manipulation_component)
  target_compile_definitions(test_named_poses PRIVATE "POSES_FILE=\"${poses_file}\"")

  ament_add_gtest(test_manipulation_server test/test_manipulation_server.cpp)
  target_link_libraries(test_manipulation_server manipulation_component)
  target_compile_definitions(test_manipulation_server PRIVATE "POSES_FILE=\"${poses_file}\"")
endif()

ament_package()
