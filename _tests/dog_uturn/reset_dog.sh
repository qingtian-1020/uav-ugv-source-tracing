#!/usr/bin/env bash
# reset_dog.sh -- 用 gz set_pose 把 b2 复位到出生点，避免翻倒后重启整个场景。
# 用法: bash reset_dog.sh [x] [y] [z] [yaw_deg]
set +u
source /opt/ros/jazzy/setup.bash

X=${1:--4.0}; Y=${2:--6.0}; Z=${3:-0.45}; YAW=${4:-0}
YZ=$(python3 -c "import math;print(round(math.sin(math.radians($YAW)/2),6))")
WW=$(python3 -c "import math;print(round(math.cos(math.radians($YAW)/2),6))")

echo "[reset] b2 → ($X, $Y, $Z) yaw=${YAW}°"
gz service -s /world/chemical_plant_v4/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req "name: \"b2\", position: {x: $X, y: $Y, z: $Z}, orientation: {x: 0, y: 0, z: $YZ, w: $WW}" 2>&1 | tail -2

sleep 2
echo "[check] 复位后位姿:"
gz model -m b2 -p 2>/dev/null | tail -4
