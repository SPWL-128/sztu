cmake_minimum_required(VERSION 3.8)
project(exp6_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/NavigateTo.action"
  "action/Grasp.action"
  "action/Place.action"
  "action/ExecuteTask.action"
  "action/SkillCommand.action"
  "msg/BlockDetection.msg"
  "msg/BlockDetectionArray.msg"
  "srv/DetectBlocks.srv"
  "srv/Attach.srv"
  "srv/Detach.srv"
  "srv/SetArmPose.srv"
  "srv/PlanStance.srv"
  "srv/SetRlPolicy.srv"
  "srv/LoadFloor.srv"
  "srv/SetFloor.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
