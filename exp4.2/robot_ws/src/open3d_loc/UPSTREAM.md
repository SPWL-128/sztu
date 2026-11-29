# Source and local integration

Imported the BSD-3-Clause ROS 2 `open3d_loc` implementation from the existing
`go2_course1_projects/ros2_ws/src/open3d_loc` project (parent checkout
`2f9128e9`; see LICENSE). This is source vendoring: no build or runtime paths
refer to that workspace. Registration uses the Ubuntu `libopen3d-dev` CPU library.

Local adaptations: A1 IMU-to-base extrinsic, separate estimated `nav_base`,
continuous local base odometry, explicit localization readiness / freshness,
reset-safe registration worker, and this workspace's Gazebo FAST-LIO launch.
