cmake_minimum_required(VERSION 3.8)
project(exp6_mission)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(exp6_interfaces REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(mission_server
  src/mission_server.cpp
  src/event_logger.cpp
  src/skill_action_node.cpp
  src/nodes.cpp
)
target_include_directories(mission_server PRIVATE include)
ament_target_dependencies(mission_server
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  exp6_interfaces
  ament_index_cpp
  behaviortree_cpp_v3
)
target_link_libraries(mission_server yaml-cpp nlohmann_json::nlohmann_json)

install(TARGETS mission_server
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY bt
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_event_logger
    test/test_event_logger.cpp
    src/event_logger.cpp
  )
  target_include_directories(test_event_logger PRIVATE include)
  target_link_libraries(test_event_logger nlohmann_json::nlohmann_json)

  ament_add_gtest(test_retry_if_retryable
    test/test_retry_if_retryable.cpp
    src/nodes.cpp
    src/event_logger.cpp
  )
  target_include_directories(test_retry_if_retryable PRIVATE include)
  ament_target_dependencies(test_retry_if_retryable
    rclcpp
    rclcpp_action
    exp6_interfaces
    behaviortree_cpp_v3
  )
  target_link_libraries(test_retry_if_retryable nlohmann_json::nlohmann_json)

  ament_add_gtest(test_tree_load
    test/test_tree_load.cpp
    src/nodes.cpp
    src/skill_action_node.cpp
    src/event_logger.cpp
  )
  target_include_directories(test_tree_load PRIVATE include)
  ament_target_dependencies(test_tree_load
    rclcpp
    rclcpp_action
    exp6_interfaces
    behaviortree_cpp_v3
  )
  target_link_libraries(test_tree_load nlohmann_json::nlohmann_json)
endif()

ament_package()
