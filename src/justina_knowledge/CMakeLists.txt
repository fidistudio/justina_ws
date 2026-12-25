cmake_minimum_required(VERSION 3.20)
project(justina_knowledge LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(justina_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

set(warnings $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

# The core: the arena, the people and the questions about them. No ROS, so the tests link
# only this.
add_library(knowledge_core STATIC
  src/arena.cpp
  src/person_registry.cpp
  src/world_state_service.cpp
)
target_compile_features(knowledge_core PUBLIC cxx_std_20)
target_compile_options(knowledge_core PRIVATE ${warnings})
set_target_properties(knowledge_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(knowledge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(knowledge_core PRIVATE yaml-cpp::yaml-cpp)

# The node as a component; the macro also builds the executable 'knowledge'.
add_library(knowledge_component SHARED src/knowledge_manager_node.cpp)
target_compile_options(knowledge_component PRIVATE ${warnings})
target_link_libraries(knowledge_component PRIVATE
  knowledge_core
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${justina_interfaces_TARGETS}
  ${std_srvs_TARGETS}
)
rclcpp_components_register_node(knowledge_component
  PLUGIN "justina_knowledge::KnowledgeManagerNode"
  EXECUTABLE knowledge
)

install(TARGETS knowledge_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_person_registry test/test_person_registry.cpp)
  target_link_libraries(test_person_registry knowledge_core)

  ament_add_gtest(test_world_state test/test_world_state.cpp)
  target_link_libraries(test_world_state knowledge_core)
  target_compile_definitions(test_world_state PRIVATE
    TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
    ARENAS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config/arenas"
  )
endif()

ament_package()
