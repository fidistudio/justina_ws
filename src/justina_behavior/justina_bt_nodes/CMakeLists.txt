cmake_minimum_required(VERSION 3.20)
project(justina_bt_nodes LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# One library with every BT node and the pieces that prepare Skills. The
# executive links it and calls registerNodes(); no plugin loading at run time.
add_library(${PROJECT_NAME} SHARED
  src/add_objects.cpp
  src/adjust_base_action.cpp
  src/announce.cpp
  src/ask_image_action.cpp
  src/back_up_action.cpp
  src/choose_object.cpp
  src/detect_objects_action.cpp
  src/detect_sound_action.cpp
  src/face_object.cpp
  src/face_point.cpp
  src/follow_behind_action.cpp
  src/forget_people.cpp
  src/gaze_action.cpp
  src/get_destination.cpp
  src/get_robot_pose.cpp
  src/get_search_plan.cpp
  src/handover_action.cpp
  src/has_word.cpp
  src/interpret_action.cpp
  src/is_holding.cpp
  src/is_near.cpp
  src/keep_objects_on.cpp
  src/listen_action.cpp
  src/mission_clock.cpp
  src/move_to_named_pose_action.cpp
  src/navigate_to_action.cpp
  src/next_person.cpp
  src/perceive_people_action.cpp
  src/perceive_placement_action.cpp
  src/pick_action.cpp
  src/place_action.cpp
  src/prepare_skill.cpp
  src/read_object.cpp
  src/register_nodes.cpp
  src/release_skill.cpp
  src/remember_person.cpp
  src/resolve_location.cpp
  src/say_action.cpp
  src/skill_lifecycle_client.cpp
  src/skill_registry.cpp
  src/update_object.cpp
  src/wait_for_call.cpp
  src/wait_for_door.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_compile_options(${PROJECT_NAME} PRIVATE ${warnings})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  behaviortree_cpp::behaviortree_cpp
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${justina_interfaces_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  behaviortree_cpp
  behaviortree_ros2
  diagnostic_msgs
  geometry_msgs
  justina_interfaces
  lifecycle_msgs
  nav2_msgs
  rclcpp
  sensor_msgs
  std_srvs
  tf2_ros
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)

  ament_add_gtest(test_add_objects test/test_add_objects.cpp)
  target_link_libraries(test_add_objects ${PROJECT_NAME})

  ament_add_gtest(test_announce test/test_announce.cpp)
  target_link_libraries(test_announce ${PROJECT_NAME} rclcpp_lifecycle::rclcpp_lifecycle)

  ament_add_gtest(test_detect_objects test/test_detect_objects.cpp)
  target_link_libraries(test_detect_objects ${PROJECT_NAME} rclcpp_lifecycle::rclcpp_lifecycle)

  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions ${PROJECT_NAME})

  ament_add_gtest(test_drained_action_node test/test_drained_action_node.cpp)
  target_link_libraries(test_drained_action_node ${PROJECT_NAME})

  ament_add_gtest(test_keep_objects_on test/test_keep_objects_on.cpp)
  target_link_libraries(test_keep_objects_on ${PROJECT_NAME})

  ament_add_gtest(test_mission_clock test/test_mission_clock.cpp)
  target_link_libraries(test_mission_clock ${PROJECT_NAME})

  ament_add_gtest(test_next_person test/test_next_person.cpp)
  target_link_libraries(test_next_person ${PROJECT_NAME})

  ament_add_gtest(test_prepare_skill test/test_prepare_skill.cpp)
  target_link_libraries(test_prepare_skill ${PROJECT_NAME} rclcpp_lifecycle::rclcpp_lifecycle)

  ament_add_gtest(test_skill_policy test/test_skill_policy.cpp)
  target_link_libraries(test_skill_policy ${PROJECT_NAME} rclcpp_lifecycle::rclcpp_lifecycle)

  ament_add_gtest(test_wait_for_call test/test_wait_for_call.cpp)
  target_link_libraries(test_wait_for_call ${PROJECT_NAME})

  ament_add_gtest(test_wait_for_door test/test_wait_for_door.cpp)
  target_link_libraries(test_wait_for_door ${PROJECT_NAME})
endif()

ament_package()
