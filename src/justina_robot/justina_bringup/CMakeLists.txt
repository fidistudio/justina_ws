cmake_minimum_required(VERSION 3.20)
project(justina_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/go_to_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME go_to_pose
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_poses test/test_poses.py)
endif()

ament_package()
