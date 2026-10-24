cmake_minimum_required(VERSION 3.8)
project(exp6_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/gen_robot_sdf.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/m1_bringup.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME m1_bringup)

ament_package()
