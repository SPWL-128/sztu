#!/usr/bin/env bash
# 验收脚本模板。复制为 mN_<name>.sh 后修改。
#
# 契约：
#   - 退出码 0 = PASS，非 0 = FAIL
#   - 末尾输出 RESULT / SUMMARY / EVIDENCE
#   - 结果写入 evidence/mN_<name>/<timestamp>/
#   - 判定使用真值（/<ns>/odom_ground_truth 或 Gazebo entity state）
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="mN_name"
# shellcheck source=lib.sh
source "$HERE/lib.sh"

log "start $MILESTONE"

# 1) 清场
# bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true

# 2) 启动与就绪等待（示例，按实际修改）
# bash "$ROOT/scripts/start_bg.sh" sim \
#   ros2 launch exp6_bringup exp6_sim.launch.py gui:=false
# wait_for_log "$LOG_DIR/sim.log" "Safe controller startup completed" 180

# 3) 执行与判定
# check_cmd "topic_alive" ros2 topic list
# record "custom_metric" PASS "value=..."

# 4) 收尾
# bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true

write_summary "$MILESTONE"
