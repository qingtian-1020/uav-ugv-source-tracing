#!/usr/bin/env bash
# noise_proof.sh -- 决定性取证：在"真值恒为 0"的位置连续采样，
# 若 gas_meas 出现非零值而 gas_ppm 恒为 0，则噪声项确实在跑。
# 光有 status=BELOW_LOD 不够（那只能证明 LOD 分支跑了，不能证明噪声项跑）。
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
cd "$HOME/uav_dog_plume" || exit 1
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_SOFTWARE=0

ros2 launch plume_bringup uav_gas_ab.launch.py headless:=true rviz:=false \
    dashboard:=false > /tmp/np_launch.log 2>&1 &
LP=$!
sleep 32

timeout 8 ros2 topic echo /plume/uav/gas_meas --field data > /tmp/np_meas.txt 2>/dev/null
timeout 8 ros2 topic echo /plume/uav/gas_ppm  --field data > /tmp/np_true.txt 2>/dev/null

echo "=== gas_ppm（真值）样本数 / 非零样本数 ==="
grep -c array /tmp/np_true.txt
grep -e array /tmp/np_true.txt | grep -v -e "\[0.0, 0.0, 0.0\]" | wc -l

echo "=== gas_meas（量测）样本数 / 非零样本数 ==="
grep -c array /tmp/np_meas.txt
grep -e array /tmp/np_meas.txt | grep -v -e "\[0.0, 0.0, 0.0\]" | wc -l

echo "=== gas_meas 前 12 个样本 ==="
grep -e array /tmp/np_meas.txt | head -12

kill -INT "$LP" 2>/dev/null
sleep 3
pkill -9 -f gz_si[m]
echo done
