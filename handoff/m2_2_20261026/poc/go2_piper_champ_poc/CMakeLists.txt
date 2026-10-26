cmake_minimum_required(VERSION 3.8)
project(go2_piper_champ_poc)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/poc_supervisor.py
  scripts/heading_hold.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
