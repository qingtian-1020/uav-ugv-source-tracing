#!/usr/bin/env bash
# start_b2.sh -- 只起 b2 节点（场景已在跑），前台日志写到 /tmp/b2_node.log
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
ROOT="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/share/click_nav_v8"
BIN="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/lib/click_nav_v8/click_nav_node"
PY="$HOME/.venv-colcon/bin/python"
pkill -f "click_nav_node --platform b2" 2>/dev/null
sleep 2
"$PY" "$BIN" --platform b2 --root "$ROOT" \
  --config "$ROOT/config/platforms_v4.json" --ros-args -r __node:=click_nav_b2 \
  > /tmp/b2_node.log 2>&1 &
echo "b2 pid=$!"
