#!/usr/bin/env bash
# verify_sensor_model_live.sh -- 运行态取证：AB launch 打开 sensor_model 后，
# gas_ppm（真值）与 gas_meas（带噪声+滞后）应当是两条不同的数值流。
# 用 --field data 只取值，避免被 layout 段刷屏。
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
cd "$HOME/uav_dog_plume" || exit 1
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_SOFTWARE=0

ros2 launch plume_bringup uav_gas_ab.launch.py headless:=true rviz:=false \
    dashboard:=false > /tmp/vsm_launch.log 2>&1 &
LP=$!
sleep 32

echo "=== A) 模型自述（来自 launch 日志）==="
grep -e sensor_model_ON /tmp/vsm_launch.log | head -2
grep -e sensor_model /tmp/vsm_launch.log | head -2

echo
echo "=== B) /plume/uav 下的话题 ==="
ros2 topic list 2>/dev/null | grep -e plume/uav

echo
echo "=== C) 真值 gas_ppm.data ==="
timeout 15 ros2 topic echo /plume/uav/gas_ppm --once --field data 2>/dev/null

echo "=== D) 量测 gas_meas.data ==="
timeout 15 ros2 topic echo /plume/uav/gas_meas --once --field data 2>/dev/null

echo "=== E) 状态位 status.data（0=OK 1=BELOW_LOD 2=SAT 3=INVALID）==="
timeout 15 ros2 topic echo /plume/uav/status --once --field data 2>/dev/null

echo "=== F) 补偿位姿 pose_eff_h2s（话题名是小写）==="
timeout 15 ros2 topic echo /plume/uav/pose_eff_h2s --once --field pose.position 2>/dev/null

echo "=== G) 传感器自检 sensor_diag（若有）==="
timeout 8 ros2 topic echo /plume/uav/sensor_diag --once 2>/dev/null | head -14

kill -INT "$LP" 2>/dev/null
sleep 3
pkill -9 -f gz_si[m]
echo done
