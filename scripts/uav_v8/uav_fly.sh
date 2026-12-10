#!/bin/bash
# ============================================================
# 一键飞到指定点并悬停（自动 source 工作区，不需要你手动 source）
#
# 用法：
#   ./scripts/uav_v8/uav_fly.sh                # 默认飞到 (30,95) 高 6 m 悬停 60 s
#   ./scripts/uav_v8/uav_fly.sh 30,95 6 60     # 指定 x,y / 高度 / 悬停秒数
#   ./scripts/uav_v8/uav_fly.sh 30,95 6 -1     # -1 = 无限悬停，Ctrl-C 时自动降落
#
# 结束方式：dwell 到点或 Ctrl-C 都会**自动降落到地面**再退出。
# （只发零速会随风漂出围墙 —— 4 m/s 西南风实测每分钟漂 5 m 以上）
#
# 为什么需要这个脚本：ros2 run 需要先 source install/setup.bash，
# 漏了就会报 "Package 'plume_bringup' not found"（本项目踩过）。
# ============================================================

source /opt/ros/jazzy/setup.bash
source /home/cdb/uav_dog_plume/gaden_ws/install/setup.bash 2>/dev/null || true
source /home/cdb/uav_dog_plume/ros2_ws/install/setup.bash

TARGET="${1:-30,95}"
ALT="${2:-6}"
DWELL="${3:-60}"

# 先确认后端在跑（/uav/odom 有数据），否则飞控收不到指令只会干瞪眼
if ! ros2 topic list 2>/dev/null | grep -qx "/uav/odom"; then
  echo "[ERROR] 没看到 /uav/odom —— 仿真没起，先跑 ./scripts/uav_v8/run_gas_v8.sh"
  exit 1
fi

echo "[uav_fly] target=$TARGET altitude=$ALT dwell=${DWELL}s"
exec ros2 run plume_bringup fly_to --ros-args \
  -p target:="$TARGET" -p altitude:="$ALT" -p dwell:="$DWELL"
