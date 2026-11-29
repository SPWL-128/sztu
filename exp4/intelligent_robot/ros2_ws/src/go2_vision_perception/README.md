# Go2 color tracking experiment

This package contains the complete RGB-D color-target experiment migrated into
this workspace. The red cube has priority over the blue cart. The controller
tracks a visible target, turns in place after losing it, and allows short-lived
keyboard commands to override automatic commands.

Build from `ros2_ws`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select go2_vision_perception
source scripts/setup_communication.sh local
```

Run in separate terminals (run `source scripts/setup_communication.sh local`
from `ros2_ws` in every terminal first):

```bash
ros2 launch go2_vision_perception exp1_vision.launch.py
ros2 launch go2_vision_perception tracking.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_keyboard
ros2 launch go2_vision_perception cart_control.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cart/cmd_vel_keyboard
```

Useful checks:

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /target_tracker/state
ros2 topic echo /target_tracker/distance
ros2 topic echo /cmd_vel
```
