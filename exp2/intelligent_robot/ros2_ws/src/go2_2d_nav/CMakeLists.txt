cmake_minimum_required(VERSION 3.8)
project(go2_2d_nav)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS
    scripts/odom_tf_bridge.py
    scripts/velodyne_ring_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
