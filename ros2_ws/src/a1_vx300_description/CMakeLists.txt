cmake_minimum_required(VERSION 3.8)
project(a1_vx300_description)

find_package(ament_cmake REQUIRED)

ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/a1_vx300_description.dsv.in")

install(DIRECTORY config urdf vendor
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)

ament_package()
