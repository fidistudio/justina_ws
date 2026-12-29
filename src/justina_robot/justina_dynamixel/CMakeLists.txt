cmake_minimum_required(VERSION 3.20)
project(justina_dynamixel LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/dynamixel_system.cpp
  src/joint_calibration.cpp
  src/motor_bus.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_compile_options(${PROJECT_NAME} PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  dynamixel_sdk::dynamixel_sdk
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

# controller_manager loads it by name; no other package links to it.
pluginlib_export_plugin_description_file(hardware_interface justina_dynamixel.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  ament_add_gtest(test_joint_calibration test/test_joint_calibration.cpp)
  target_link_libraries(test_joint_calibration ${PROJECT_NAME})
  ament_add_gtest(test_dynamixel_system test/test_dynamixel_system.cpp test/fake_motors.cpp)
  target_link_libraries(test_dynamixel_system ${PROJECT_NAME} ${lifecycle_msgs_TARGETS})
endif()

ament_package()
