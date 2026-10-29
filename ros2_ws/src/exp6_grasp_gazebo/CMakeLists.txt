cmake_minimum_required(VERSION 3.8)
project(exp6_grasp_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(exp6_interfaces REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)

add_library(exp6_attach_plugin SHARED src/attach_plugin.cpp)
ament_target_dependencies(exp6_attach_plugin
  rclcpp std_msgs exp6_interfaces gazebo_ros)
target_link_libraries(exp6_attach_plugin ${GAZEBO_LIBRARIES})
target_include_directories(exp6_attach_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})

install(TARGETS exp6_attach_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_dependencies(rclcpp std_msgs exp6_interfaces gazebo_ros)
ament_package()
