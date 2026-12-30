cmake_minimum_required(VERSION 3.20)
project(justina_manipulation LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The node as a component; the macro also builds the executable 'manipulation'.
add_library(manipulation_component SHARED
  src/arm_allocator.cpp
  src/arm_controller.cpp
  src/arm_motions.cpp
  src/grasp_planner.cpp
  src/gripper_controller.cpp
  src/hand_watcher.cpp
  src/handover.cpp
  src/manipulation_server.cpp
  src/named_poses.cpp
  src/pick.cpp
  src/place.cpp
  src/scene_editor.cpp
)
target_compile_features(manipulation_component PUBLIC cxx_std_20)
target_compile_options(manipulation_component PRIVATE ${warnings})
target_include_directories(manipulation_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(manipulation_component PUBLIC
  Eigen3::Eigen
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2_ros::tf2_ros
  ${control_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${justina_interfaces_TARGETS}
  ${moveit_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)
target_link_libraries(manipulation_component PRIVATE
  rclcpp_components::component
  tf2_eigen::tf2_eigen
  tf2_geometry_msgs::tf2_geometry_msgs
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

  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(justina_bringup REQUIRED)
  set(poses_file "${justina_bringup_DIR}/../config/poses.yaml")

  ament_add_gtest(test_named_poses test/test_named_poses.cpp)
  target_link_libraries(test_named_poses manipulation_component)
  target_compile_definitions(test_named_poses PRIVATE "POSES_FILE=\"${poses_file}\"")

  ament_add_gtest(test_grasp_planner test/test_grasp_planner.cpp)
  target_link_libraries(test_grasp_planner manipulation_component)

  ament_add_gtest(test_arm_allocator test/test_arm_allocator.cpp)
  target_link_libraries(test_arm_allocator manipulation_component)

  ament_add_gtest(test_hand_watcher test/test_hand_watcher.cpp)
  target_link_libraries(test_hand_watcher manipulation_component)

  ament_add_gmock(test_pick test/test_pick.cpp)
  target_link_libraries(test_pick manipulation_component)
  target_compile_definitions(test_pick PRIVATE "POSES_FILE=\"${poses_file}\"")

  ament_add_gtest(test_manipulation_server test/test_manipulation_server.cpp)
  target_link_libraries(test_manipulation_server manipulation_component)
  target_compile_definitions(test_manipulation_server PRIVATE "POSES_FILE=\"${poses_file}\"")
endif()

ament_package()
