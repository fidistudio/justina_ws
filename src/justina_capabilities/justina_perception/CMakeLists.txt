cmake_minimum_required(VERSION 3.20)
project(justina_perception LANGUAGES CXX)

# geometric_shapes looks for Boost: use the config file that Boost installs, not
# the FindBoost module, which CMake 3.30 removed.
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The geometry: from a depth image to points, and the boxes of the robot. It
# needs messages but no node, so the unit tests link only this.
add_library(points_geometry STATIC
  src/depth_projection.cpp
  src/robot_body.cpp
)
target_compile_features(points_geometry PUBLIC cxx_std_20)
target_compile_options(points_geometry PRIVATE ${warnings})
set_target_properties(points_geometry PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(points_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(points_geometry
  PUBLIC
    Eigen3::Eigen
    sensor_msgs::sensor_msgs_library
    ${sensor_msgs_TARGETS}
  PRIVATE
    geometric_shapes::geometric_shapes
    urdf::urdf
)

# The node as a component; the macro also builds the executable 'points_filter'.
add_library(points_filter_component SHARED src/points_filter.cpp)
target_compile_options(points_filter_component PRIVATE ${warnings})
target_link_libraries(points_filter_component
  PUBLIC
    points_geometry
    message_filters::message_filters
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    tf2_ros::tf2_ros
    ${justina_interfaces_TARGETS}
    ${std_msgs_TARGETS}
  PRIVATE
    rclcpp_components::component
    tf2::tf2
    tf2_eigen::tf2_eigen
)
rclcpp_components_register_node(points_filter_component
  PLUGIN "justina_perception::PointsFilter"
  EXECUTABLE points_filter
)

install(TARGETS points_filter_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_projection test/test_depth_projection.cpp)
  target_link_libraries(test_depth_projection points_geometry)

  ament_add_gtest(test_robot_body test/test_robot_body.cpp)
  target_link_libraries(test_robot_body points_geometry)

  ament_add_gtest(test_points_filter test/test_points_filter.cpp)
  target_link_libraries(test_points_filter points_filter_component)
endif()

ament_package()
