cmake_minimum_required(VERSION 3.20)
project(justina_controller_configuration LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
