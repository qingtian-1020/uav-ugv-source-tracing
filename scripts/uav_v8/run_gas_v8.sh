#!/bin/bash
# 一键启动：无人机 + v8 气体场 + 三维观察台（RViz）+ 出图存档台（仪表盘）
#   ./scripts/uav_v8/run_gas_v8.sh                 # 全套（GUI + RViz + 仪表盘）
#   ./scripts/uav_v8/run_gas_v8.sh headless:=true  # 无 GUI（雷达仍需渲染）
#   ./scripts/uav_v8/run_gas_v8.sh rviz:=false dashboard:=false
#   ./scripts/uav_v8/run_gas_v8.sh gpu:=false      # 显卡异常时回退软件渲染
set -e

source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
export UAV_DOG_BASE="$HOME/uav_dog_plume"
export GZ_SIM_RESOURCE_PATH="$UAV_DOG_BASE/models:$UAV_DOG_BASE"
export DISPLAY="${DISPLAY:-:0}"

# OpenGL 走 d3d12（真 GPU）而不是 llvmpipe（CPU 软光栅）。launch 里也会下发
# 同样三个变量，这里再设一遍是为了让本脚本里手工起的 gz/rviz 也一致。
if [ "${UAV_GAS_GPU:-1}" != "0" ]; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
  export LIBGL_ALWAYS_SOFTWARE=0
fi

ros2 launch plume_bringup uav_gas_v8.launch.py "$@"
