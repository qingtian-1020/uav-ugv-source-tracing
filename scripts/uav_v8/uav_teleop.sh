#!/bin/bash
# ============================================================
# 键盘遥控无人机（另开终端跑）
#
# teleop_twist_keyboard 默认键位：
#   i / ,      前进 / 后退（机头方向）
#   j / l      左转 / 右转（偏航）
#   t / b      上升 / 下降
#   k          急停（全零；其它未定义键同样是全零，等价于"松手"）
#   J / L      （大写，需按住 Shift）机身左移 / 右移（横移）
#   I          大写 I 与 i 完全相同（前进），不是平移
#   q/z w/x e/c  调速度
#   CTRL-C     退出（退出前会自动发零速）
#
# 必须知道的点：
#  1. 速度控制器**默认已使能**：2026-11-11 实测，不打招呼直接发 cmd_vel
#     飞机就会动（6 s 前进 3.5 m）。/uav/enable 是"禁用开关"——发 false
#     会立刻失去推力掉高。本脚本仍以 1 Hz 续发 true，作用是防止之前有人
#     发过 false 把飞机锁死。
#  2. 水平线速度是**机体系**（yaw=162° 时发 y=+1 会沿世界 -y 飞）。
#     所以 i 永远是"往机头指的方向飞"，与指南针无关。
#  3. 按键时**终端窗口必须有焦点**（点一下窗口再按），否则按键不进程序。
#
# 注意：退出时只发零速，飞机会**随风缓慢漂移**（4 m/s 西南风，约 0.2 m/s）。
#  要让它停在原位，用 ./scripts/uav_v8/uav_fly.sh（带位置保持 + 自动降落）。
# ============================================================

source /opt/ros/jazzy/setup.bash
source /home/cdb/uav_dog_plume/ros2_ws/install/setup.bash 2>/dev/null || true

if ! ros2 topic list 2>/dev/null | grep -qx "/uav/odom"; then
  echo "[ERROR] 没看到 /uav/odom —— 仿真没起，先跑 ./scripts/uav_v8/run_gas_v8.sh"
  exit 1
fi

# 后台持续发解锁，退出时一并清掉
ros2 topic pub -r 1 /uav/enable std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1 &
EN_PID=$!
trap 'kill $EN_PID 2>/dev/null; pkill -f "teleop_twist_keyboard.*uav/cmd_vel" 2>/dev/null' EXIT INT TERM

echo "[teleop] 已自动解锁（/uav/enable = true @1Hz）"
echo "[teleop] 先点一下本窗口再按键；i 前进  t 上升  b 下降  k 急停"
echo

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/uav/cmd_vel
