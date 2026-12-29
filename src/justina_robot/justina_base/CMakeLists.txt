cmake_minimum_required(VERSION 3.20)
project(justina_base LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The limits and the brake. Plain C++ with no ROS: the simulated base uses it
# too, and its unit tests do not need a node.
add_library(velocity_command STATIC
  src/velocity_command.cpp
  src/velocity_limits.cpp
)
target_compile_features(velocity_command PUBLIC cxx_std_20)
target_compile_options(velocity_command PRIVATE ${warnings})
target_include_directories(velocity_command PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
set_target_properties(velocity_command PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The node. It knows the base only through BaseConnection, so it is built and
# tested without the library of Festo.
add_library(robotino_driver_node STATIC src/robotino_driver.cpp)
target_compile_options(robotino_driver_node PRIVATE ${warnings})
target_link_libraries(robotino_driver_node PUBLIC
  velocity_command
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# The library of Festo only comes as a .deb, which the image of the Robotino
# installs. Without it, everything but the executable is built.
find_path(ROBOTINO_API2_INCLUDE_DIR rec/robotino/api2/Com.h PATHS /opt/robotino/include)
find_library(ROBOTINO_API2_LIBRARY rec_robotino_api2 PATHS /opt/robotino/lib)
if(ROBOTINO_API2_INCLUDE_DIR AND ROBOTINO_API2_LIBRARY)
  add_library(robotino_api2 UNKNOWN IMPORTED)
  set_target_properties(robotino_api2 PROPERTIES
    IMPORTED_LOCATION "${ROBOTINO_API2_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${ROBOTINO_API2_INCLUDE_DIR}"
  )

  add_executable(robotino_driver src/main.cpp src/robotino_connection.cpp)
  target_compile_options(robotino_driver PRIVATE ${warnings})
  target_link_libraries(robotino_driver PRIVATE
    robotino_driver_node robotino_api2 ${lifecycle_msgs_TARGETS})
  install(TARGETS robotino_driver RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "Robotino API2 not found: robotino_driver will not be built")
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS velocity_command
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_limits test/test_velocity_limits.cpp)
  target_link_libraries(test_velocity_limits velocity_command)
  ament_add_gtest(test_velocity_command test/test_velocity_command.cpp)
  target_link_libraries(test_velocity_command velocity_command)
  ament_add_gtest(test_robotino_driver test/test_robotino_driver.cpp)
  target_link_libraries(test_robotino_driver robotino_driver_node ${lifecycle_msgs_TARGETS})
endif()

ament_package()
