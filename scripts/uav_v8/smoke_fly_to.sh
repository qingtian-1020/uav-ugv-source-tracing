#!/usr/bin/env bash
# smoke_fly_to.sh -- 验证 fly_to 的超时/卡死补丁没有破坏正常飞行。
# 两个用例：A 可达航点（应 rc=0）；B 厂房内不可达航点（应 rc=2 且 ~15s 内退出）
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
cd "$HOME/uav_dog_plume" || exit 1
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_SOFTWARE=0

ros2 launch plume_bringup uav_gas_v8.launch.py headless:=true rviz:=false \
    dashboard:=false ste:=false series:=false > /tmp/smoke_launch.log 2>&1 &
LP=$!
sleep 30

echo "--- A: 可达 (26,90) alt 5.0 dwell 5"
ros2 run plume_bringup fly_to --ros-args -p target:="26,90" \
    -p altitude:=5.0 -p dwell:=5 -p abort_after:=60.0 > /tmp/smoke_a.log 2>&1
echo "A rc=$?"

echo "--- B: 不可达 (20,46) alt 4.0（联合车间实体内部）"
T0=$(date +%s)
ros2 run plume_bringup fly_to --ros-args -p target:="20,46" \
    -p altitude:=4.0 -p dwell:=5 -p abort_after:=90.0 > /tmp/smoke_b.log 2>&1
echo "B rc=$?  elapsed=$(( $(date +%s) - T0 ))s"
tail -3 /tmp/smoke_b.log

kill -INT "$LP" 2>/dev/null
sleep 3
pkill -9 -f gz_si[m]
echo done
