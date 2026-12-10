#!/bin/bash
# Build the plume_bringup ROS 2 package (Python, symlink install).
set +u
source /opt/ros/jazzy/setup.bash
WS=$HOME/uav_dog_plume/ros2_ws
COLCON=$HOME/.venv-colcon/bin/colcon

cd "$WS" || exit 1
echo "=== colcon build ==="
"$COLCON" build --symlink-install --parallel-workers 4 2>&1 | tail -40
echo "BUILD_EXIT=${PIPESTATUS[0]}"

echo
echo "=== executables registered ==="
if [ -f "$WS/install/plume_bringup/lib/plume_bringup/plume_sensor" ]; then
    echo "  plume_sensor   OK"
else
    echo "  plume_sensor   MISSING"
fi
ls "$WS/install/plume_bringup/lib/plume_bringup" 2>/dev/null
echo
echo "=== launch files ==="
ls "$WS/install/plume_bringup/share/plume_bringup/launch" 2>/dev/null
