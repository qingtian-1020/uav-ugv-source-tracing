#!/usr/bin/env bash
# batch_v4_rate4.sh -- 最终成功率测量：每个任务前把三台平台一起复位，
# 狗从同一个 spawn 出发，无人机挪到远离狗的角落（避免 _target_parked 拒单）。
#   T1-T3：3 m 正后方掉头（180°）
#   T4   ：5 m 正后方（行进 + 掉头）
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"

ROOT="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/share/click_nav_v8"
BIN="$HOME/uav_dog_plume/ros2_ws/install/click_nav_v8/lib/click_nav_v8/click_nav_node"
PY="$HOME/.venv-colcon/bin/python"
OUT=/tmp/batch_v4_result4.txt
: > "$OUT"

pkill -f "click_nav_node --platform b2" 2>/dev/null
sleep 2
echo "[start] b2"
"$PY" "$BIN" --platform b2 --root "$ROOT" \
  --config "$ROOT/config/platforms_v4.json" --ros-args -r __node:=click_nav_b2 \
  > /tmp/b2_node.log 2>&1 &
NODE_PID=$!
sleep 10

for i in $(seq 1 25); do
  curl -s -o /dev/null -w "%{http_code}" --max-time 2 http://127.0.0.1:8766/api/status \
    | grep -q 200 && { echo "[ready] HTTP 8766（第 $i 次）"; break; }
  sleep 1
done

run_one() {
  local tag="$1" dist="$2" timeout="$3"
  echo "" | tee -a "$OUT"
  echo "########## $tag  (dist=$dist) ##########" | tee -a "$OUT"
  bash "$HOME/uav_dog_plume/_tests/dog_uturn/reset_all.sh" 2>&1 | grep -E '^\[reset\]' | tee -a "$OUT"
  sleep 7
  python3 "$HOME/uav_dog_plume/_tests/dog_uturn/http_uturn.py" --dist "$dist" --timeout "$timeout" 2>&1 | tee -a "$OUT"
  echo "[$tag] rc=${PIPESTATUS[0]}" | tee -a "$OUT"
  sleep 2
}

run_one "T1-uturn3m" 3.0 130
run_one "T2-uturn3m" 3.0 130
run_one "T3-uturn3m" 3.0 130
run_one "T4-travel5m" 5.0 190

echo "" | tee -a "$OUT"
echo "########## 汇总 ##########" | tee -a "$OUT"
grep -E '^##########|^结论|^倾角峰值|^倾角分布|^连续超|^转过角度|^用时|^状态|support_timeout|settle_timeout|^\[T' "$OUT" | tee -a "$OUT"

kill "$NODE_PID" 2>/dev/null
sleep 1
echo "[done] 结果在 $OUT"
