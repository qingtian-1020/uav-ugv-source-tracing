#!/bin/bash
# 停机：launch 由 setsid 拉起时，kill -9 <launch pid> 只杀 launch，
# 子进程会变孤儿继续占 8765-8768，下一轮三节点 Errno 98 秒退，
# 但 ros2 node list 还能看到上一轮的节点 —— 表现是"节点活着但没功能"。
#
# 2026-12-07 加固（GUI 模式恢复后必须的）：
#   1) 补 plume_dashboard / plume_bringup / controller_manager / spawner / gz-gui。
#      plume_dashboard 对 SIGTERM 不敏感（Qt 循环），必须 -9；
#      gz sim 是 wrapper，真正的渲染进程是子进程 "gz sim gui"，只按
#      "gz sim" 匹配有时会剩一个 gui 独占 GL 上下文，下次开窗黑屏。
#   2) 残留判据改成逐 pattern 统计（原来那条正则漏掉 dashboard 和 gz-gui）。
#   3) 残留 >0 或端口未释放时退出码 1，脚本里能直接判断"没停干净"。
set +u

PATTERNS=(
  click_nav_sim.launch
  click_nav_v8/plume_viz
  click_nav_v8/world_buildings
  click_nav_scan_mapper
  click_nav_node
  click_nav_gateway
  visual_bridge
  sensor_suite
  dog_cmd_adapter
  velocity_trim
  px4_offboard_bridge
  sample_points
  parameter_bridge
  robot_state_publisher
  gaden_player
  plume_dashboard          # 手动试跑/演示用的仪表盘，不在 launch 里，但会抢渲染
  plume_bringup
  controller_manager
  spawner
  rviz2
  gz-gui                   # gz-sim8 的 GUI 子进程可执行名
  "gz sim"
)

# pkill -f 可能命中调用本脚本的命令行，排除自身
SELF=$$
matches () {
  pgrep -f -- "$1" 2>/dev/null | grep -vx "$SELF"
}

echo "STOP_ALL 开始（${#PATTERNS[@]} 项 pattern）"

# ---- 第一轮：SIGTERM，让节点自己收尾（关 srv、发 stop）----
for p in "${PATTERNS[@]}"; do
  if [ -n "$(matches "$p")" ]; then
    echo "  TERM  $p"
    pkill -f -- "$p" 2>/dev/null
  fi
done
sleep 3

# ---- 第二轮：还活着的直接 -9（dashboard / gz-gui 基本只吃这一轮）----
KILLED=0
for p in "${PATTERNS[@]}"; do
  if [ -n "$(matches "$p")" ]; then
    echo "  KILL  $p"
    pkill -9 -f -- "$p" 2>/dev/null
    KILLED=$((KILLED + 1))
  fi
done
sleep 1
echo "STOP_ALL 第二轮强杀 pattern 数=${KILLED}"

# ---- 验收：逐 pattern 数残留，顺便把命中的命令行打出来 ----
LEFT=0
DETAIL=""
for p in "${PATTERNS[@]}"; do
  n=$(matches "$p" | wc -l)
  if [ "$n" -gt 0 ]; then
    LEFT=$((LEFT + n))
    DETAIL="${DETAIL}
    [${n}] ${p} -> $(matches "$p" | tr '\n' ' ')"
  fi
done
echo "STOP_ALL 残留进程=${LEFT}"
[ -n "$DETAIL" ] && echo "$DETAIL"

# ---- 网关端口必须释放，否则下一轮三节点 Errno 98 秒退 ----
PORTS=$(ss -ltn 2>/dev/null | grep -cE ':876[5-8]')
if [ "$PORTS" -eq 0 ]; then
  echo "STOP_ALL 网关端口已释放（8765-8768）"
else
  echo "STOP_ALL !! 网关端口仍占用 ${PORTS} 个："
  ss -ltnp 2>/dev/null | grep -E ':876[5-8]'
fi

if [ "$LEFT" -eq 0 ] && [ "$PORTS" -eq 0 ]; then
  exit 0
fi
exit 1
