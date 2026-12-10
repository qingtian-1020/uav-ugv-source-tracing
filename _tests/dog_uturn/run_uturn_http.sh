#!/usr/bin/env bash
# run_uturn_http.sh -- 起 b2 节点 → 走 HTTP 发掉头目标 → 收工杀节点。
# 一条命令内完成整个生命周期：节点不能活过命令边界（后台进程随 shell 退出被回收）。
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"

ROOT="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/share/click_nav_v8"
BIN="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/lib/click_nav_v8/click_nav_node"
PY="$HOME/.venv-colcon/bin/python"

pkill -f "click_nav_node --platform b2" 2>/dev/null
sleep 2
echo "[start] b2"
"$PY" "$BIN" --platform b2 --root "$ROOT" \
  --config "$ROOT/config/platforms_v4.json" --ros-args -r __node:=click_nav_b2 \
  > /tmp/b2_node.log 2>&1 &
NODE_PID=$!
sleep 12

# 等 HTTP 就绪
for i in $(seq 1 20); do
  if curl -s -o /dev/null -w "%{http_code}" --max-time 2 http://127.0.0.1:8766/api/status | grep -q 200; then
    echo "[ready] HTTP 8766 可用（第 $i 次尝试）"
    break
  fi
  sleep 1
done

echo "[probe] 180° 掉头（HTTP）"
python3 "$HOME/uav_dog_plume/_tests/dog_uturn/http_uturn.py" --dist 3.0 --timeout 185
RC=$?

echo "[done] rc=$RC"
kill "$NODE_PID" 2>/dev/null
sleep 1
echo "--- 节点日志 ---"
tail -20 /tmp/b2_node.log
exit $RC
