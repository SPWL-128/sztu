#!/usr/bin/env bash
set -eo pipefail
go2arm_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$go2arm_script_dir/setup_go2arm.sh"
mode="${1:-demo}"
if (($#)); then shift; fi
case "$mode" in
  demo) launch_file=physics_mission.launch.py; defaults=("gui:=${GUI:-true}" "physical_grasp:=${PHYSICAL_GRASP:-true}" "assisted_grasp:=${ASSISTED_GRASP:-true}");;
  navigation) launch_file=floor1_navigation.launch.py; defaults=("gui:=${GUI:-true}" "rviz:=${RVIZ:-true}");;
  simulation) launch_file=teleop_test.launch.py; defaults=("gui:=${GUI:-true}");;
  mapping) launch_file=course1_mapping.launch.py; defaults=("gui:=${GUI:-true}" "rviz:=${RVIZ:-true}");;
  course-nav) launch_file=course1_nav_2d.launch.py; defaults=("gui:=${GUI:-true}" "rviz:=${RVIZ:-true}");;
  keyboard) exec ros2 run go2_piper_bringup teleop_keyboard "$@";;
  gate) launch_file=wbc_gate.launch.py; defaults=("gui:=${GUI:-false}");;
  -h|--help)
    echo "Usage: $0 {demo|navigation|simulation|keyboard|mapping|course-nav|gate} [name:=value ...]"
    echo "GUI=false RVIZ=false: headless; SOFTWARE_RENDERING=true: Mesa rendering"
    exit 0;;
  *) echo "Unknown mode: $mode (use --help)" >&2; exit 2;;
esac
if ! ros2 pkg prefix go2_piper_bringup >/dev/null 2>&1; then
  echo "Build the workspace first: $go2arm_script_dir/build_go2arm.sh" >&2
  exit 1
fi
exec ros2 launch go2_piper_bringup "$launch_file" "${defaults[@]}" "$@"
