cmake_minimum_required(VERSION 3.20)
project(justina_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes robots ros2_control rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py)
endif()

ament_package()
