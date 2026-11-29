#!/usr/bin/env bash
# 实验二 拓展A（阶段2）：**真正注入"建图起点 ≠ 定位起点"** 的重定位对照实验。
#
# 与旧版 reloc_bench.sh 的区别：旧版只在同一套栈上发布 /initialpose，机器人实际
# 出生点没变，所以"默认策略"其实没被难住；本脚本用 gazebo launch 的
# world_init_x / world_init_y / world_init_heading（**单位：米 / 弧度**）
# 让机器狗在**定位阶段真的出生在别处、朝向不同**，再对比：
#   none  ：不干预，open3d_loc 用配置里的 initial_pose=[0,0,0]（=假设在建图起点）
#   corr  ：2D 投影互相关粗配准（一次给出初值）
#   multi ：多初值（x/y/yaw 网格）搜索 + 按 /localization_3d_confidence 择优
#
# 每组流程：清场 → 仿真(带偏移) → FAST-LIO → open3d_loc → none →
#           重启 open3d_loc（避免上一次收敛状态污染）→ corr → 重启 → multi → 清场
#
# 用法: scripts/reloc_offset_bench.sh [组名...]      # 不传则跑全部 4 组
#       RELOC_NONE_DUR=40 RELOC_DWELL=2.2 scripts/reloc_offset_bench.sh d1
# 注意：不要开 set -u——ROS 的 setup.bash 会引用未定义变量。
set -o pipefail
ROOT=/home/spwl/week3/exp2
cd "$ROOT" || exit 1
source scripts/env.sh

PCD="${ROOT}/maps/exp2_raw.pcd"
PUB="${ROOT}/config/open3d_loc_fastinit.yaml"     # 加快单次 ICP 反馈（3帧/1s）
NONE_DUR="${RELOC_NONE_DUR:-40}"
DWELL="${RELOC_DWELL:-2.2}"
GROUP_LIST="$*"

# 组定义：tag spawn_x spawn_y spawn_heading(rad) 是否跑 corr
#   d1: 1.0 m 位置偏移
#   d2: 3.8 m 位置偏移（房间另一侧）
#   d3: 只有 90° 朝向不一致（位置仍在建图起点）
#   d4: 4 m 位置 + 180° 朝向（最难）
group_def() {
  case "$1" in
    d1) echo "1.0 0.0 0.0 no"  ;;
    d2) echo "3.5 -1.5 0.0 corr" ;;
    d3) echo "0.0 0.0 1.5708 corr" ;;
    d4) echo "-3.5 2.0 3.1416 no" ;;
  esac
}

GROUPS_FILE="${ROOT}/notes/reloc2_groups.csv"
[ -f "$GROUPS_FILE" ] || echo "tag,spawn_x,spawn_y,spawn_heading_deg" > "$GROUPS_FILE"

wait_for() {  # wait_for <日志> <grep模式> <超时秒> <说明>
  local log="$1" pat="$2" timeout="$3" what="$4" start
  start=$(date +%s)
  while true; do
    if [ -f "$log" ] && grep -qE "$pat" "$log" 2>/dev/null; then
      echo "  [就绪] $what（$(($(date +%s) - start))s）"; return 0
    fi
    if [ $(($(date +%s) - start)) -gt "$timeout" ]; then
      echo "  [超时] $what 未就绪，日志尾部："; tail -12 "$log" 2>/dev/null; return 1
    fi
    sleep 2
  done
}

start_loc() {  # start_loc <tag>
  bash scripts/start_bg.sh "loc2_$1.log" open3d_loc open3d_loc.launch.py \
    map_path:="${PCD}" config_file:="${PUB}" use_sim_time:=true rviz:=false >/dev/null
  wait_for "logs/loc2_$1.log" "Open3D localization ready" 300 "open3d_loc($1)" || return 1
  sleep 8   # 让在线点云攒几帧
}

run_mode() {  # run_mode <tag> <mode> [额外参数...]
  local tag="$1" mode="$2"; shift 2
  local out_base="notes/reloc2_${tag}_${mode}"
  echo "----- [$(date +%H:%M:%S)] ${tag} / mode=${mode} -----"
  python3 scripts/global_relocalize.py --map "$PCD" --mode "$mode" "$@" \
    --out-json "${out_base}.json" --out-csv "${out_base}_hist.csv" \
    > "logs/reloc2_${tag}_${mode}.log" 2>&1
  grep -E "模式=|定位误差:|估计位姿|真值位姿|没有拿到|rejected|candidate" \
    "logs/reloc2_${tag}_${mode}.log" | tail -8
}

run_group() {  # run_group <tag> <x> <y> <heading_rad> <do_corr>
  local tag="$1" x="$2" y="$3" hdg="$4" corr="$5"
  echo "===== [$(date +%H:%M:%S)] 组 ${tag}：出生点 world(${x}, ${y}) heading=${hdg}rad ====="
  bash scripts/stop_all.sh >/dev/null 2>&1
  sleep 3

  bash scripts/start_bg.sh "sim_${tag}.log" go2_config gazebo_mid360.launch.py \
    use_slam:=true rviz:=false gui:=false \
    world_init_x:="${x}" world_init_y:="${y}" world_init_heading:="${hdg}" >/dev/null
  wait_for "logs/sim_${tag}.log" "Safe controller startup completed" 200 "仿真(${tag})" || return 1

  bash scripts/start_bg.sh "flio_${tag}.log" fast_lio mapping.launch.py \
    config_path:="${ROOT}/config" config_file:=mid360_sim_nosave.yaml \
    use_sim_time:=true rviz:=false >/dev/null
  wait_for "logs/flio_${tag}.log" "Initialize the map kdtree" 120 "FAST-LIO(${tag})" || return 1

  # 真值核对：确认"注入"确实生效（robot 在 map≈world 系里的真实位姿）
  {
    echo "== 出生点注入核对 =="
    timeout 25 ros2 topic echo --once /odom/ground_truth 2>/dev/null |
      grep -E "^\s+(x|y|z|w):" | head -8
  } > "logs/reloc2_${tag}_gt.txt" 2>&1
  cat "logs/reloc2_${tag}_gt.txt"

  start_loc "$tag" || return 1

  # ① 基线：默认初值（initial_pose=[0,0,0]）能否自行收敛
  run_mode "$tag" none --duration "$NONE_DUR" --baseline-wait 0

  if [ "$corr" = "corr" ]; then
    bash scripts/stop_bg.sh "loc2_${tag}.log" >/dev/null 2>&1; sleep 5
    start_loc "$tag" || return 1
    run_mode "$tag" corr --verify 15 --scan-frames 12 --scan-wait 30 --yaw-step 15
  fi

  # ② 改进：紧容差 2D 打分（chamfer）全局搜索 → 注入最优初值并复验
  #    与 multi 的区别：不依赖定位节点的 fitness（矩形外墙会让 180° 镜像解
  #    也拿到高 fitness），而是用"扫描点到最近地图点的距离"直接给候选打分。
  bash scripts/stop_bg.sh "loc2_${tag}.log" >/dev/null 2>&1; sleep 5
  start_loc "$tag" || return 1
  run_mode "$tag" chamfer --scan-frames 12 --scan-wait 30 --verify 15 \
    --chamfer-step 0.5 --chamfer-yaw-step 10 --chamfer-margin 0.005

  # ③ 对照：多初值网格扫描 + confidence 择优（RELOC_MULTI=1 时也跑）
  if [ "${RELOC_MULTI:-0}" = "1" ]; then
    bash scripts/stop_bg.sh "loc2_${tag}.log" >/dev/null 2>&1; sleep 5
    start_loc "$tag" || return 1
    run_mode "$tag" multi --dwell "$DWELL" --coarse-step 2.0 \
      --coarse-yaws 0 90 180 270 --x-min -4.5 --x-max 4.5 --y-min -3.5 --y-max 3.5
  fi

  echo "${tag},${x},${y},${hdg}" >> "$GROUPS_FILE"
  bash scripts/stop_all.sh >/dev/null 2>&1
  sleep 3
}

if [ -z "$GROUP_LIST" ]; then GROUP_LIST="d1 d2 d3 d4"; fi
for g in $GROUP_LIST; do
  def=$(group_def "$g")
  [ -z "$def" ] && { echo "未知组: $g"; continue; }
  run_group "$g" $def
done

echo "===== 汇总 ====="
python3 scripts/reloc_offset_summary.py
