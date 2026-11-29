#!/usr/bin/env bash
# 抓取当前 X 显示 (:0) 的整屏截图到 captures 目录。
# 用法: scripts/screenshot.sh <名称> [显示:0.0]
set -euo pipefail
NAME="${1:?用法: screenshot.sh <名称> [display]}"
DISPLAY_ID="${2:-:0.0}"
OUT_DIR="/home/spwl/week3/exp1/captures"
mkdir -p "${OUT_DIR}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT_DIR}/${STAMP}_${NAME}.png"
GEO="$(DISPLAY="${DISPLAY_ID}" xdpyinfo 2>/dev/null | awk '/dimensions:/{print $2}')"
GEO="${GEO:-1920x1080}"
# 用 ffmpeg 的 x11grab 抓一帧（无需 scrot/import）
ffmpeg -loglevel error -y -f x11grab -video_size "${GEO}" -i "${DISPLAY_ID}" -frames:v 1 "${OUT}"
echo "${OUT}"
