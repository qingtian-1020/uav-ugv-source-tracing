#!/bin/bash
# Phase 4: build GADEN (ROS 2) with colcon
set +u
source /opt/ros/jazzy/setup.bash

GADEN=~/uav_dog_plume/third_party/gaden
WS=~/uav_dog_plume/gaden_ws
COLCON=~/.venv-colcon/bin/colcon

echo "=== 1. re-link packages ==="
rm -rf "$WS/src"
mkdir -p "$WS/src"
for p in gaden_common gaden_environment gaden_filament_simulator \
         gaden_msgs gaden_player gaden_preprocessing \
         simulated_anemometer simulated_gas_sensor simulated_tdlas; do
  ln -sfn "$GADEN/$p" "$WS/src/$p"
  echo "  $p"
done

echo
echo "=== 2. dependency probe (non-fatal) ==="
for d in Eigen3 PCL OpenCV Qt5; do
  printf '  %-10s ' "$d"
  case $d in
    Eigen3) ls -d /usr/include/eigen3 2>/dev/null ;;
    PCL)    ls -d /usr/include/pcl-* 2>/dev/null | head -1 ;;
    OpenCV) ls -d /usr/include/opencv4 2>/dev/null ;;
    Qt5)    ls -d /usr/lib/x86_64-linux-gnu/cmake/Qt5 2>/dev/null ;;
  esac
  echo
done

echo
echo "=== 3. colcon build ==="
cd "$WS" || exit 1
"$COLCON" build \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --parallel-workers 4 2>&1 | tail -140

echo "BUILD_EXIT=${PIPESTATUS[0]}"

