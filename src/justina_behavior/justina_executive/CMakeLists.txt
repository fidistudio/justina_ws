cmake_minimum_required(VERSION 3.20)
project(justina_executive LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(justina_bt_nodes REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(yaml-cpp REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The part that only takes the messages of ROS, so that its tests do not need a node.
add_library(executive_core STATIC
  src/plan_amender.cpp
  src/plan_compiler.cpp
  src/plan_narrator.cpp
  src/plan_scheduler.cpp
  src/task_catalog.cpp
)
target_compile_features(executive_core PUBLIC cxx_std_20)
target_compile_options(executive_core PRIVATE ${warnings})
set_target_properties(executive_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(executive_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(executive_core
  PUBLIC ${justina_interfaces_TARGETS}
  PRIVATE nlohmann_json::nlohmann_json yaml-cpp::yaml-cpp
)

# The executive as a component; the macro also builds the stand-alone
# executable 'executive'.
add_library(executive_component SHARED
  src/executive_node.cpp
  src/mission_runner.cpp
  src/mission_server.cpp
  src/plan_nodes.cpp
)
target_compile_features(executive_component PUBLIC cxx_std_20)
target_compile_options(executive_component PRIVATE ${warnings})
target_include_directories(executive_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(executive_component PUBLIC
  ament_index_cpp::ament_index_cpp
  behaviortree_cpp::behaviortree_cpp
  executive_core
  justina_bt_nodes::justina_bt_nodes
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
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
  # Every ROS node waits half a second for its server, and here there is none.
  ament_add_gtest(test_missions test/test_missions.cpp TIMEOUT 420)
  target_link_libraries(test_missions executive_component nlohmann_json::nlohmann_json)
  target_compile_definitions(test_missions PRIVATE
    MISSIONS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees/missions"
    TASKS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/tasks.yaml"
  )

  ament_add_gtest(test_plan_amender test/test_plan_amender.cpp)
  target_link_libraries(test_plan_amender executive_core)
  target_compile_definitions(test_plan_amender PRIVATE
    TASKS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/tasks.yaml"
  )

  ament_add_gtest(test_plan_scheduler test/test_plan_scheduler.cpp)
  target_link_libraries(test_plan_scheduler executive_core)

  ament_add_gtest(test_plans test/test_plans.cpp)
  target_link_libraries(test_plans executive_core)
  target_compile_definitions(test_plans PRIVATE
    TASKS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/tasks.yaml"
  )

  ament_add_gtest(test_task_catalog test/test_task_catalog.cpp)
  target_link_libraries(test_task_catalog executive_core nlohmann_json::nlohmann_json)
  target_compile_definitions(test_task_catalog PRIVATE
    TASKS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/tasks.yaml"
  )
endif()

ament_package()
