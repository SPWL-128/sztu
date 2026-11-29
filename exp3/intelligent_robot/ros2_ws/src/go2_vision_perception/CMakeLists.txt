cmake_minimum_required(VERSION 3.8)
project(go2_vision_perception)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetBBox2D.msg"
  DEPENDENCIES std_msgs
)

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(
  PROGRAMS
    go2_vision_perception/cart_command_guard.py
    go2_vision_perception/dog_command_mux.py
    go2_vision_perception/follow_controller.py
    go2_vision_perception/tracker_node.py
    go2_vision_perception/yolo_tracker_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
