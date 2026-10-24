cmake_minimum_required(VERSION 3.8)
project(go2_piper_description)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/native_runtime.sh.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo_model_path.dsv.in")

set(LEGACY_URDF "${CMAKE_CURRENT_SOURCE_DIR}/legacy/urdf/go2_piper.urdf")
set(POLICY_CONTRACT "${CMAKE_CURRENT_SOURCE_DIR}/../go2_piper_wbc/config/policy_contract.yaml")
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/urdf")
set(GENERATED_URDF "${GENERATED_DIR}/go2_piper_ros2.urdf")
set(GENERATED_DEMO_URDF "${GENERATED_DIR}/go2_piper_demo.urdf")
set(GENERATED_SDF "${GENERATED_DIR}/go2_piper_ros2.sdf")
set(GENERATED_DEMO_SDF "${GENERATED_DIR}/go2_piper_demo.sdf")
set(STARTUP_POSE "${CMAKE_CURRENT_SOURCE_DIR}/config/startup_pose.json")
set(GENERATED_MESH_DIR "${CMAKE_CURRENT_BINARY_DIR}/meshes")
set(LIVOX_MESH "${CMAKE_CURRENT_SOURCE_DIR}/../livox_laser_simulation/meshes/livox_mid360.dae")

# Dereference the legacy workspace symlinks at configure time so the installed
# ROS 2 package contains complete visual meshes instead of depending on Gazebo
# resolving absolute host symlinks at runtime.
file(GLOB GO2_DAE_FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/legacy/meshes/go2_dae/*.dae")
file(GLOB PIPER_DAE_FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/legacy/meshes/piper_dae/*.dae")
file(MAKE_DIRECTORY "${GENERATED_MESH_DIR}/go2_dae" "${GENERATED_MESH_DIR}/piper_dae")
file(COPY ${GO2_DAE_FILES} DESTINATION "${GENERATED_MESH_DIR}/go2_dae")
file(COPY ${PIPER_DAE_FILES} DESTINATION "${GENERATED_MESH_DIR}/piper_dae")
add_custom_command(
  OUTPUT "${GENERATED_URDF}"
  COMMAND ${CMAKE_COMMAND} -E make_directory "${GENERATED_DIR}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/convert_legacy_urdf.py"
          --input "${LEGACY_URDF}" --output "${GENERATED_URDF}"
          --controllers "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/controllers.yaml"
          --contract "${POLICY_CONTRACT}" --startup-pose "${STARTUP_POSE}"
  DEPENDS "${LEGACY_URDF}" "${POLICY_CONTRACT}" "${STARTUP_POSE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/scripts/convert_legacy_urdf.py"
  VERBATIM
)
add_custom_command(
  OUTPUT "${GENERATED_DEMO_URDF}"
  COMMAND ${CMAKE_COMMAND} -E make_directory "${GENERATED_DIR}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/convert_legacy_urdf.py"
          --input "${LEGACY_URDF}" --output "${GENERATED_DEMO_URDF}"
          --controllers "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/controllers.yaml"
          --contract "${POLICY_CONTRACT}" --startup-pose "${STARTUP_POSE}" --demo-plugins
  DEPENDS "${LEGACY_URDF}" "${POLICY_CONTRACT}" "${STARTUP_POSE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/scripts/convert_legacy_urdf.py"
  VERBATIM
)
add_custom_target(generate_ros2_urdf ALL DEPENDS "${GENERATED_URDF}" "${GENERATED_DEMO_URDF}")

# Gazebo spawns the SDF (not the URDF) so that the robot can start directly in
# its policy natural pose via <initial_position>; the URDF is still used for
# robot_state_publisher and ros2_control description lookups.
add_custom_command(
  OUTPUT "${GENERATED_SDF}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sdf.py"
          --input "${GENERATED_URDF}" --output "${GENERATED_SDF}" --pose "${STARTUP_POSE}"
  DEPENDS "${GENERATED_URDF}" "${STARTUP_POSE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sdf.py"
  VERBATIM
)
add_custom_command(
  OUTPUT "${GENERATED_DEMO_SDF}"
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sdf.py"
          --input "${GENERATED_DEMO_URDF}" --output "${GENERATED_DEMO_SDF}" --pose "${STARTUP_POSE}"
  DEPENDS "${GENERATED_DEMO_URDF}" "${STARTUP_POSE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sdf.py"
  VERBATIM
)
add_custom_target(generate_ros2_sdf ALL DEPENDS "${GENERATED_SDF}" "${GENERATED_DEMO_SDF}")

install(FILES
  "${GENERATED_URDF}" "${GENERATED_DEMO_URDF}"
  "${GENERATED_SDF}" "${GENERATED_DEMO_SDF}"
  DESTINATION share/${PROJECT_NAME}/urdf)
set(GO2_PIPER_CONTROLLERS "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/controllers.yaml")
foreach(GZ_FORMAT sdf urdf)
  configure_file(urdf/go2_piper_ros2_gz.${GZ_FORMAT}
    "${GENERATED_DIR}/go2_piper_ros2_gz.${GZ_FORMAT}" @ONLY)
  install(FILES "${GENERATED_DIR}/go2_piper_ros2_gz.${GZ_FORMAT}"
    DESTINATION share/${PROJECT_NAME}/urdf)
endforeach()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${GENERATED_MESH_DIR}/"
  DESTINATION share/${PROJECT_NAME}/meshes)
install(FILES "${LIVOX_MESH}"
  DESTINATION share/${PROJECT_NAME}/meshes)
install(DIRECTORY models/pickup_table
  DESTINATION share/${PROJECT_NAME})
# exp6_bringup generates per-robot namespaced SDFs at launch time from the
# installed scripts, so they must be part of the share directory.
install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)
# The M1/M6 runtime generator needs the original ROS 1 URDF; the already
# converted go2_piper_ros2_gz.urdf must not be fed back into the converter.
install(FILES legacy/urdf/go2_piper.urdf
  DESTINATION share/${PROJECT_NAME}/legacy/urdf)
ament_package()
