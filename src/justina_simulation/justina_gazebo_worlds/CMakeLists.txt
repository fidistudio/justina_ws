cmake_minimum_required(VERSION 3.20)
project(justina_gazebo_worlds LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

# The worlds refer to ../models, so both folders must stay side by side.
install(DIRECTORY models tools worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_worlds test/test_worlds.py)
endif()

ament_package()
