#!/bin/bash
# 一键启动 v8 厂区 + sjtu_quad_px4（GitHub 机体外观 + PX4 传感器组 + 8 线激光雷达）
#
#   ./run_uav_v8.sh               有界面（Gazebo GUI，需要 WSLg）
#   ./run_uav_v8.sh --headless    无界面（雷达仍需渲染，故加 --headless-rendering）
#   ./run_uav_v8.sh --bridge      同时起 ROS 2 桥接（需要 source /opt/ros/jazzy）
#   ./run_uav_v8.sh --headless --bridge
#
# 起飞（另开一个终端）：
#   gz topic -t /uav/enable -m gz.msgs.Boolean -p "data: true"
#   gz topic -t /uav/cmd_vel -m gz.msgs.Twist -p "linear: {x: 0, y: 0, z: 1.0}"
# 悬停：把 z 改成 0 再发一次。降落：持续发 z: -1.0。

set -u

ROOT=/home/cdb/uav_dog_plume
WORLD=$ROOT/worlds/chemical_plant_v8_uav.world
BRIDGE_CFG=$ROOT/ros2_ws/src/plume_bringup/config/gz_bridge_uav.yaml

export GZ_SIM_RESOURCE_PATH=$ROOT/models:$ROOT

HEADLESS=0
BRIDGE=0
for a in "$@"; do
  case "$a" in
    --headless) HEADLESS=1 ;;
    --bridge)   BRIDGE=1 ;;
    *) echo "unknown option: $a"; exit 1 ;;
  esac
done

if [ ! -f "$WORLD" ]; then
  echo "world missing: $WORLD"
  echo "run: python3 $ROOT/scripts/uav_v8/gen_gz_world.py"
  exit 1
fi

if [ $BRIDGE -eq 1 ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge \
    --ros-args -p config_file:="$BRIDGE_CFG" &
  echo "ros_gz_bridge started (config: $BRIDGE_CFG)"
  sleep 2
fi

echo "world : $WORLD"
echo "res   : $GZ_SIM_RESOURCE_PATH"

if [ $HEADLESS -eq 1 ]; then
  exec gz sim -s -r --headless-rendering -v 2 "$WORLD"
else
  exec gz sim -r -v 2 "$WORLD"
fi
