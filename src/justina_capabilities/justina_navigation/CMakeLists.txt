cmake_minimum_required(VERSION 3.20)
project(justina_navigation LANGUAGES CXX)

find_package(action_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# Plain C++ with no ROS, so the unit tests do not need a node.
add_library(speed_limit_policy STATIC src/speed_limit_policy.cpp)
target_compile_features(speed_limit_policy PUBLIC cxx_std_20)
target_compile_options(speed_limit_policy PRIVATE ${warnings})
target_include_directories(speed_limit_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(speed_limit_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Whom to follow and where to stand. It has messages but no node.
add_library(follow_goal STATIC src/follow_goal.cpp src/target_tracker.cpp)
target_compile_features(follow_goal PUBLIC cxx_std_20)
target_compile_options(follow_goal PRIVATE ${warnings})
target_include_directories(follow_goal PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(follow_goal PUBLIC ${justina_interfaces_TARGETS} rclcpp::rclcpp)
set_target_properties(follow_goal PROPERTIES POSITION_INDEPENDENT_CODE ON)

# How fast to go to a pose that is near. Plain C++ too.
add_library(base_follower STATIC src/base_follower.cpp)
target_compile_features(base_follower PUBLIC cxx_std_20)
target_compile_options(base_follower PRIVATE ${warnings})
target_include_directories(base_follower PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(base_follower PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A plugin of the behavior_server of Nav2.
add_library(adjust_base_behavior SHARED src/adjust_base.cpp)
target_compile_options(adjust_base_behavior PRIVATE ${warnings})
target_link_libraries(adjust_base_behavior
  PUBLIC
    base_follower
    nav2_behaviors::nav2_spin_behavior
    nav2_core::nav2_core
    nav2_ros_common::nav2_ros_common
    nav2_util::nav2_util_core
    rclcpp::rclcpp
    ${action_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${justina_interfaces_TARGETS}
  PRIVATE
    pluginlib::pluginlib
    tf2::tf2
)
pluginlib_export_plugin_description_file(nav2_core behavior_plugins.xml)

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

add_library(follow_person_component SHARED src/follow_person_server.cpp)
target_compile_options(follow_person_component PRIVATE ${warnings})
target_link_libraries(follow_person_component
  PUBLIC
    follow_goal
    nav2_ros_common::nav2_ros_common
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
    ${justina_interfaces_TARGETS}
    ${nav2_msgs_TARGETS}
  PRIVATE
    rclcpp_components::component
    tf2::tf2
)
rclcpp_components_register_node(follow_person_component
  PLUGIN "justina_navigation::FollowPersonServer"
  EXECUTABLE follow_person
)

install(
  TARGETS adjust_base_behavior stability_guard_component camera_guard_component
          follow_person_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY behavior_trees config launch rviz DESTINATION share/${PROJECT_NAME})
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

  ament_add_gtest(test_base_follower test/test_base_follower.cpp)
  target_link_libraries(test_base_follower base_follower)

  ament_add_gtest(test_adjust_base test/test_adjust_base.cpp)
  target_link_libraries(test_adjust_base adjust_base_behavior tf2_ros::tf2_ros)

  ament_add_gtest(test_follow_goal test/test_follow_goal.cpp)
  target_link_libraries(test_follow_goal follow_goal)

  ament_add_gtest(test_follow_person_server test/test_follow_person_server.cpp)
  target_link_libraries(test_follow_person_server follow_person_component)

  ament_add_gtest(test_camera_guard test/test_camera_guard.cpp)
  target_link_libraries(test_camera_guard camera_guard_component ${sensor_msgs_TARGETS})
endif()

ament_package()
