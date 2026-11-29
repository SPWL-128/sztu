#!/usr/bin/env bash
# Static anti-cheat scan for the active exp6 runtime.
#
# Vendored go2_piper_gazebo_plugins still contains the legacy base_stabilizer
# and grasp SetWorldPose sources; they are not launched by m2_2 (ADR-0014).
# This scan therefore checks the self-developed runtime/config/world assets and
# the bring-up monitoring path, not the vendored legacy library.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
FAIL=0
SELF_EXCLUDE=(--exclude='check_no_cheats.sh' --exclude='*.md' --exclude='*.pyc')
ACTIVE_RUNTIME=(
  config assets/worlds assets/models
  ros2_ws/src/exp6_bringup
  ros2_ws/src/exp6_navigation
  ros2_ws/src/exp6_locomotion
  ros2_ws/src/exp6_common
  ros2_ws/src/exp6_interfaces
  ros2_ws/src/exp6_perception
  ros2_ws/src/exp6_mission
  ros2_ws/src/exp6_skill_server
)

scan() {
  local name="$1" pattern="$2"
  shift 2
  local hits
  hits="$(grep -RInE "${SELF_EXCLUDE[@]}" \
    --exclude-dir=build --exclude-dir=install --exclude-dir=log \
    "$pattern" "$@" 2>/dev/null || true)"
  if [ -n "$hits" ]; then
    echo "[no-cheats] $name"
    echo "$hits" | sed 's/^/  /'
    FAIL=1
  fi
}

scan "physical_target_from_gazebo" "physical_target_from_gazebo" \
  ros2_ws/src config
scan "write_base_pose" "base_stabilizer|SetWorldPose" "${ACTIVE_RUNTIME[@]}"
scan "teleport-cube" "SetEntityState" "${ACTIVE_RUNTIME[@]}"

# get_entity_state is allowed only in bring-up monitoring / acceptance / tools.
hits="$(grep -RInE "${SELF_EXCLUDE[@]}" \
  --exclude-dir=build --exclude-dir=install --exclude-dir=log \
  'get_entity_state' ros2_ws/src/exp6_bringup \
  ros2_ws/src/exp6_skill_server config 2>/dev/null || true)"
if [ -n "$hits" ]; then
  while IFS= read -r line; do
    [ -z "$line" ] && continue
    case "$line" in
      ros2_ws/src/exp6_bringup/scripts/m1_bringup.py:*)
        ;;
      ros2_ws/src/exp6_skill_server/exp6_skill_server/skills/verify.py:*)
        ;;
      *)
        echo "[no-cheats] control-path get_entity_state"
        echo "  $line"
        FAIL=1
        ;;
    esac
  done <<< "$hits"
fi

if [ "$FAIL" -ne 0 ]; then
  echo "[no-cheats] FAIL: violations found"
  exit 1
fi
echo "[no-cheats] PASS: no forbidden control-path patterns"
