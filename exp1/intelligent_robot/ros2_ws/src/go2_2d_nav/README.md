# GO2 Velodyne 2D SLAM / localization / navigation

This package adapts the 2D functions from `~/ROS2-Gazebo-GO2` to this
workspace's Gazebo Classic GO2 model and CHAMP controller.

## Interfaces

- Point cloud: `/velodyne_points` (`sensor_msgs/PointCloud2`, frame `velodyne`)
- 2D ring band: `/velodyne_points_2d` (VLP-16 rings 7-9 by default)
- Filtered 2D scan: `/scan` (`sensor_msgs/LaserScan`, frame `base_footprint`)
- Odometry: `/odom`, with TF `odom -> base_footprint`
- Robot TF: `base_footprint -> base_link -> velodyne`
- Velocity command: `/cmd_vel`
- Global TF from SLAM or AMCL: `map -> odom`

For simulation, the lightweight odometry bridge projects Gazebo's stable
`/odom/ground_truth` pose onto the 2D plane and publishes `/odom` plus
`odom -> base_footprint`. CHAMP's leg-contact estimate remains available on
`/odom/raw` for diagnostics, but it is not fed to SLAM or Nav2 because its
startup transient can be invalid. The wrapper disables the two optional
`robot_localization` EKFs. Both the planar odometry and the residual body
height/roll/pitch in `base_footprint -> base_link` come from the same Gazebo
pose, which keeps the Velodyne ground filter level while the robot walks.

## ROS 2 network isolation

Every terminal used by this workspace should load the same environment script.
Its `local` mode sets `ROS_LOCALHOST_ONLY=1`, so Gazebo, Nav2, RViz and
teleoperation nodes cannot discover ROS 2 nodes on other LAN computers:

```bash
cd /home/ubu22/intelligent_robot/ros2_ws
source scripts/setup_communication.sh local
```

For intentional multi-computer operation, use `lan` mode and assign a unique
domain (0-101) to the team. All cooperating computers must use the same domain;
other teams must use different domains:

```bash
source scripts/setup_communication.sh lan 37
```

After changing network mode or domain, restart all ROS 2 processes opened from
the old environment. The `local` mode stops the ROS 2 daemon automatically to
clear stale graph information.

## Build

```bash
cd /home/ubu22/intelligent_robot/ros2_ws
source scripts/setup_communication.sh local
colcon build --symlink-install --packages-up-to go2_2d_nav
source scripts/setup_communication.sh local
```

Or build the course workspace with `./scripts/build.sh`.

## Mapping

Terminal 1:

```bash
source scripts/setup_communication.sh local
ros2 launch go2_2d_nav simulation.launch.py
```

Terminal 2:

```bash
source scripts/setup_communication.sh local
ros2 launch go2_2d_nav mapping.launch.py
```

Terminal 3 (drive the robot around):

```bash
source scripts/setup_communication.sh local
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Save the occupancy map after completing the loop:

```bash
source scripts/setup_communication.sh local
ros2 run nav2_map_server map_saver_cli -f \
  /home/ubu22/intelligent_robot/ros2_ws/src/go2_2d_nav/maps/indoor
```

## AMCL localization only

Restart the simulation, then run:

```bash
source scripts/setup_communication.sh local
ros2 launch go2_2d_nav localization.launch.py \
  map:=/home/ubu22/intelligent_robot/ros2_ws/src/go2_2d_nav/maps/indoor.yaml
```

Use RViz's **2D Pose Estimate** once if the configured/saved initial estimate
is not close enough. Do not run this launch file at the same time as the full
navigation launch; navigation already starts map_server and AMCL.

## Full Nav2 navigation

Restart the simulation, then run:

```bash
source scripts/setup_communication.sh local
ros2 launch go2_2d_nav navigation.launch.py \
  map:=/home/ubu22/intelligent_robot/ros2_ws/src/go2_2d_nav/maps/indoor.yaml
```

Set the initial pose with **2D Pose Estimate**, then send a goal using
**Nav2 Goal** in RViz.

## Useful variants and checks

Headless simulation or a different world:

```bash
ros2 launch go2_2d_nav simulation.launch.py gui:=false
ros2 launch go2_2d_nav simulation.launch.py world:=/absolute/path/to/world.world
```

If the existing simulation was started directly rather than through this
package, start only the Velodyne converter:

```bash
ros2 launch go2_2d_nav lidar.launch.py
```

Then check the expected chain:

```bash
ros2 topic hz /velodyne_points
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

If `simulation.launch.py` is already running, leave `start_lidar:=false` (the
default) in the mapping/localization/navigation launch files. Set it to true
only when `/scan` is not already being published.

## MID-360 FAST-LIO mapping and navigation

The migrated MID-360 pipeline uses these interfaces:

- simulated lidar and IMU: `/livox/lidar`, `/livox/imu`
- FAST-LIO odometry and registered cloud: `/Odometry`, `/cloud_registered`
- Open3D localization TF: `map -> camera_init`
- Nav2 laser scan converted from the selected point-cloud topic: `/scan`

Build the migrated packages once:

```bash
cd /home/ubu22/intelligent_robot/ros2_ws
source scripts/setup_communication.sh local
colcon build --packages-select \
  livox_laser_simulation fast_lio pcd_to_nav2_map open3d_loc \
  go2_description go2_config
source scripts/setup_communication.sh local
```

For 3D mapping, start the simulator and FAST-LIO in separate terminals:

```bash
ros2 launch go2_config gazebo_mid360.launch.py use_slam:=true
ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360_sim.yaml use_sim_time:=true
```

Drive with `champ_teleop`. On clean FAST-LIO shutdown, the dated PCD is saved
under `src/FAST_LIO_ROS2/PCD/`. Convert it to a Nav2 map with:

```bash
ros2 run pcd_to_nav2_map convert \
  --input /absolute/path/to/map.pcd \
  --output /absolute/path/to/nav2_map/map
```

For localization and navigation, start the simulator, FAST-LIO without map
saving, Open3D localization, and Nav2 in separate terminals:

```bash
ros2 launch go2_config gazebo_mid360.launch.py \
  use_slam:=true rviz:=false

ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file /home/ubu22/intelligent_tmp/ros2_ws/src/FAST_LIO_ROS2/config/mid360_sim.yaml \
  -p use_sim_time:=true -p pcd_save.pcd_save_en:=false

ros2 launch open3d_loc open3d_loc.launch.py \
  map_path:=/absolute/path/to/map.pcd use_sim_time:=true rviz:=false

ros2 launch go2_config nav2_fastlio.launch.py \
  map:=/absolute/path/to/nav2_map/map.yaml \
  cloud_topic:=/livox/lidar use_sim_time:=true rviz:=true
```

Every terminal must source this workspace's `install/setup.bash`. Do not run
the mapping and localization FAST-LIO instances at the same time.
