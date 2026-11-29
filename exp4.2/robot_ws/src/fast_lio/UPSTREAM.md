# FAST-LIO2 source provenance

- ROS 2 port: https://github.com/Ericsii/FAST_LIO_ROS2, `ros2` branch, commit `2fffc570a25d0df172720bac034fbdb6a13d2162`.
- ikd-Tree: https://github.com/hku-mars/ikd-Tree, commit `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4` (upstream's pinned submodule).
- Algorithm: https://github.com/hku-mars/FAST_LIO (FAST-LIO2).

Sources and ikd-Tree are vendored; no download, submodule checkout or external workspace is required at build/run time. Original source copyright notices and GPL-2.0 LICENSE are retained. The upstream package.xml incorrectly said BSD; this copy follows the upstream LICENSE. See README.upstream.md for authors and original instructions.

Local changes: native Gazebo PointCloud snapshot input (lidar_type 5) with finite/range filtering, matching IMU QoS, zero-duration scan handling, gravity alignment for the tilted sensor, initialized IMU propagation time, URDF-derived inverse extrinsics, separate Gazebo mapping launch/RViz, publication of the local voxel map, independent dense PCD accumulation, an ikd-Tree snapshot guarded against background tree replacement, writable output paths, and simplified Humble CMake without the unused Python/Matplotlib dependency. The project's existing livox_ros_driver2 package provides messages only; no hardware SDK is used.

PCD export now uses an independent 2 cm voxel-centroid accumulator: all valid raw Gazebo rays are paired with their tracking scan and transformed with that scan's final pose. Tracking retains its original subsampling and 20 cm map; export retains previously visited regions independently of the local ikd-Tree. Resolution is configurable via `pcd_save.resolution` / `save_resolution`.
