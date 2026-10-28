cmake_minimum_required(VERSION 3.14)
project(unitree_guide)

set(ROBOT_TYPE A1)
set(SIMULATION ON)
set(REAL_ROBOT OFF)
set(MOVE_BASE OFF)

add_definitions(-DROBOT_TYPE_A1)
add_definitions(-DRUN_ROS -DCOMPILE_WITH_ROS -DCOMPILE_WITH_SIMULATION)
if(MOVE_BASE)
  add_definitions(-DCOMPILE_WITH_MOVE_BASE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(unitree_legged_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIR})

file(GLOB_RECURSE SRC_LIST
  "src/*/*.cpp"
  "src/*/*.cc"
)
list(FILTER SRC_LIST EXCLUDE REGEX "State_RL_test.cpp")
list(FILTER SRC_LIST EXCLUDE REGEX "IOFREEDOGSDK")

add_executable(junior_ctrl src/main.cpp ${SRC_LIST})
ament_target_dependencies(junior_ctrl
  ament_index_cpp
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
  unitree_legged_msgs
  rosgraph_msgs
  std_srvs
)
target_link_libraries(junior_ctrl -pthread)
target_compile_options(junior_ctrl PRIVATE -O3)

install(TARGETS junior_ctrl
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

ament_package()
