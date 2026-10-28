# Vendored robot assets

All assets are copied into this package; runtime does not depend on other
experiments or on external repositories.

| Directory | Source | Commit | License | Notes |
|---|---|---|---|---|
| `a1/` | https://github.com/unitreerobotics/unitree_ros → `robots/a1_description` | `7919cba47a3f68888f3b084945b0ffbf3bb3763a` | BSD-3-Clause | Official A1 xacro/URDF/meshes; `base` root is the dummy link, `trunk` is the body. |
| `vx300/` | https://github.com/Interbotix/interbotix_ros_manipulators → `interbotix_ros_xsarms/interbotix_xsarm_descriptions` | `0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9` | BSD-3-Clause | ViperX-300 xacro/meshes; `vx300.urdf` generated locally with `xacro`. |
| `d435i/` | https://github.com/IntelRealSense/realsense-ros → `realsense2_description` | `7a87097c499e3b0b69518d54a8e7a9ac1924e87c` | Apache-2.0 | D435/D435i mesh and xacro used for geometry/visuals only. |

`a1/urdf/a1.urdf` is the upstream generated URDF. `build_robot.py` renames the
A1 `trunk` link to `base`, removes the dummy `base` link, strips Gazebo tags,
and adds the arm/camera/LiDAR/ros2_control content. The original files are kept
for provenance and regeneration.

The A1 CHAMP joint/link names and the A1 CHAMP gait reference come from
https://github.com/chvmp/robots (`configs/a1_config`, BSD-3-Clause). Only the
numeric gait values are used; the joint/link maps already in
`exp6_locomotion/config/` match A1.
