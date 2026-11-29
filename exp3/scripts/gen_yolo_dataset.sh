#!/usr/bin/env bash
# 实验三 阶段3：生成 YOLO 训练集素材（仿真抓帧；随后用 scripts/autolabel_hsv.py 自动标注）
# 前置：仿真已起（exp1_vision.world，无跟踪栈），机器狗在 (0,0) 朝向 +X。
# 用法：bash scripts/gen_yolo_dataset.sh
set -u
RAW="${RAW:-notes/frames/ds_raw}"
mkdir -p "$RAW"
CF() { python3 scripts/capture_frame.py --out "$RAW/$1.png" "${@:2}" >/dev/null; }

echo "== A) 蓝小车移动样本（60 帧） =="
python3 scripts/drive_model.py ground_red_cube --x -8.5 --y 8.5
python3 scripts/cart_goto.py --x 1.2 --y -2.2 --speed 1.5 --timeout 30 >/dev/null
( CF cart_moving --n 60 --interval 0.5 --timeout 70 ) &
CAP=$!
python3 scripts/cart_goto.py --x 6.0 --y 1.2 --speed 0.45 --timeout 45 >/dev/null
python3 scripts/cart_goto.py --x 2.0 --y 2.2 --speed 0.45 --timeout 45 >/dev/null
wait $CAP

echo "== B) 红方块静态样本（8 位置 × 3 帧） =="
python3 scripts/cart_goto.py --x 8.6 --y -4.0 --speed 1.5 --timeout 30 >/dev/null
for p in "2.0 0.3" "2.6 -0.7" "3.2 0.8" "1.8 1.0" "2.2 1.4" "3.6 -0.4" "4.2 0.6" "3.0 1.6"; do
  python3 scripts/drive_model.py ground_red_cube --x ${p% *} --y ${p#* } >/dev/null
  sleep 0.7
  CF "cube_$(echo "$p" | tr ' .' '__')" --n 3 --interval 0.35 --timeout 25
done

echo "== C) 同框样本（小车 + 红方块） =="
python3 scripts/drive_model.py ground_red_cube --x 2.6 --y 0.7 >/dev/null
python3 scripts/cart_goto.py --x 4.2 --y -1.0 --speed 1.2 --timeout 25 >/dev/null
CF both_1 --n 6 --interval 0.4 --timeout 25
python3 scripts/drive_model.py ground_red_cube --x 3.2 --y 1.1 >/dev/null
python3 scripts/cart_goto.py --x 3.0 --y -1.5 --speed 1.2 --timeout 25 >/dev/null
CF both_2 --n 6 --interval 0.4 --timeout 25

echo "== D) 纯背景负样本（12 帧） =="
python3 scripts/drive_model.py ground_red_cube --x -8.5 --y 8.5 >/dev/null
python3 scripts/cart_goto.py --x 8.6 --y 4.6 --speed 1.5 --timeout 30 >/dev/null
CF empty --n 12 --interval 0.4 --timeout 25

echo "== E) 不同视角（狗转向 ±0.5 rad，各 12 帧） =="
python3 scripts/cart_goto.py --x 3.2 --y 0.0 --speed 1.2 --timeout 25 >/dev/null
for y in 0.5 -0.5; do
  python3 scripts/dog_turn.py --yaw "$y" --topic /cmd_vel | tail -1
  python3 scripts/cart_goto.py --fwd 3.2 --left -0.4 --speed 1.2 --timeout 25 >/dev/null
  CF "yaw_${y/./p}_a" --n 6 --interval 0.35 --timeout 25
  python3 scripts/cart_goto.py --fwd 2.6 --left 0.6 --speed 1.2 --timeout 25 >/dev/null
  CF "yaw_${y/./p}_b" --n 6 --interval 0.35 --timeout 25
done
python3 scripts/dog_turn.py --yaw 0 --topic /cmd_vel | tail -1

echo "== 素材统计 =="
find "$RAW" -name '*.png' | wc -l
