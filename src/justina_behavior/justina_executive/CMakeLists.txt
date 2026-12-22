cmake_minimum_required(VERSION 3.20)
project(justina_executive LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(justina_bt_nodes REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_srvs REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The executive as a component; the macro also builds the stand-alone
# executable 'executive'.
add_library(executive_component SHARED
  src/executive_node.cpp
  src/mission_runner.cpp
  src/mission_server.cpp
  src/startup_gate.cpp
)
target_compile_features(executive_component PUBLIC cxx_std_20)
target_compile_options(executive_component PRIVATE ${warnings})
target_include_directories(executive_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(executive_component PUBLIC
  ament_index_cpp::ament_index_cpp
  behaviortree_cpp::behaviortree_cpp
  justina_bt_nodes::justina_bt_nodes
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  ${std_srvs_TARGETS}
  ${justina_interfaces_TARGETS}
)
rclcpp_components_register_node(executive_component
  PLUGIN "justina_executive::ExecutiveNode"
  EXECUTABLE executive
)

install(TARGETS executive_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_missions test/test_missions.cpp)
  target_link_libraries(test_missions justina_bt_nodes::justina_bt_nodes)
  target_compile_definitions(test_missions PRIVATE
    MISSIONS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees/missions"
  )
endif()

ament_package()
