#!/bin/bash
# _tests/health_check.sh —— 一条命令体检全链路（跑起来后用）
#
# 为什么要这个：这套系统的失效方式**全都长得像"代码坏了"**：
#   · 上一轮孤儿进程占着 8765-8768 → 三节点 Errno 98 秒退，但 ros2 node list
#     里还有上一轮的节点，看起来"节点活着但没功能"；
#   · gz-gui 没起来 → 只有 RViz，看起来"仿真没动"；
#   · gpu_lidar 不出帧 → 雷达话题 publisher=1 但 echo 永远空；
#   · 狗/飞机在羽流外 → 三台读数全 0，物理正确但看着像传感器坏。
# 所以判据一律用**可观测事实**（进程数、话题频率、HTTP、服务返回），不看日志口号。
#
# 用法：  bash _tests/health_check.sh
# 退出码：失败项数（0 = 健康）
set +u
BASE=${UAV_DOG_BASE:-/home/cdb/uav_dog_plume}
LOG=${V11_LOG:-/home/cdb/fusion_stage/v11_run.log}

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash" 2>/dev/null
source "$BASE/ros2_ws/install/setup.bash"
export UAV_DOG_BASE=$BASE

# 显卡：本机 NVIDIA 3D 加速必须显式走 Mesa 的 d3d12 gallium（详见 launch 的 _gz_env）。
# 不设 GALLIUM_DRIVER 时 glxinfo 会报 llvmpipe —— 看起来"没报错"，其实是软渲染。
if [ -e /dev/dxg ] && [ -z "${GALLIUM_DRIVER:-}" ]; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  export GALLIUM_DRIVER=d3d12
  export LIBGL_ALWAYS_SOFTWARE=0
fi

FAIL=0
WARN=0
ok ()   { printf "  [ OK ] %s\n" "$*"; }
bad ()  { printf "  [FAIL] %s\n" "$*"; FAIL=$((FAIL + 1)); }
warn () { printf "  [WARN] %s\n" "$*"; WARN=$((WARN + 1)); }
num ()  { awk -v v="${1:-}" 'BEGIN{print (v==""?0:v)+0}'; }

echo "==================== 全链路体检 ===================="
echo "BASE=$BASE"
echo "LOG=$LOG"

# ---------- 0. 显卡 ----------
echo "== 0. 显卡（GUI 模式的帧率由它决定，不是可选项） =="
RENDER=$(glxinfo -B 2>/dev/null | awk -F'Device: ' '/Device:/{print $2; exit}')
ACC=$(glxinfo -B 2>/dev/null | awk '/Accelerated/{print $2; exit}')
if echo "$RENDER" | grep -qi "nvidia"; then
  ok "GL = $RENDER (Accelerated=${ACC:-?})"
elif [ -n "$RENDER" ]; then
  warn "GL = $RENDER (Accelerated=${ACC:-?}) —— 不是 NVIDIA，GUI 会慢"
else
  warn "glxinfo 拿不到 renderer（DISPLAY=${DISPLAY:-未设}）"
fi

# ---------- 1. 进程 ----------
echo "== 1. 进程 =="
# 窗口不是"进程起来就立刻有"：RViz 定在 +18 s 才启动，Qt 建窗还要几秒，
# 而网关 +15~17 s 就绪，体检常常跑在它前面 —— 必须等，不能一上来就判死。
wait_win () { # $1 = xwininfo 里的标题片段，$2 = 超时秒
  local pat="$1" t="${2:-20}" i=0
  while [ "$i" -lt "$t" ]; do
    xwininfo -root -tree 2>/dev/null | grep -qF "$pat" && return 0
    sleep 1; i=$((i + 1))
  done
  return 1
}
wait_proc () { # $1 = pgrep -f 模式，$2 = 超时秒；rviz2 要等 launch 把窗口建完
  local pat="$1" t="${2:-20}" i=0
  while [ "$i" -lt "$t" ]; do
    pgrep -f "$pat" >/dev/null 2>&1 && return 0
    sleep 1; i=$((i + 1))
  done
  return 1
}
# gz-sim 8 的 server 命令行是 "gz sim -r -s ..."，argv 里没有 "server" 字样；
# 按前缀统计再扣掉 gui 子进程，否则会误报"仿真根本没起"。
n_gz=$(pgrep -fc "^gz sim" 2>/dev/null); n_gz=${n_gz:-0}
n_gzgui=$(pgrep -fc "^gz sim gui" 2>/dev/null); n_gzgui=${n_gzgui:-0}
n_gzsrv=$((n_gz - n_gzgui))
[ "$n_gzsrv" -ge 1 ] && ok "gz sim server 在跑（$n_gzsrv 个，命令行 gz sim -r -s ...）" \
  || bad "gz sim server 不在（仿真根本没起；pgrep '^gz sim' 命中 $n_gz，其中 gui $n_gzgui）"

n_nav=$(pgrep -fc "click_nav_node" 2>/dev/null); n_nav=${n_nav:-0}
if [ "$n_nav" -eq 3 ]; then
  ok "click_nav_node ×3"
elif [ "$n_nav" -gt 3 ]; then
  bad "click_nav_node=$n_nav（>3 是上一轮孤儿双发，先跑 stop_all.sh）"
else
  bad "click_nav_node=$n_nav（应为 3）"
fi

n_gw=$(pgrep -fc "click_nav_gateway" 2>/dev/null); n_gw=${n_gw:-0}
[ "$n_gw" -ge 1 ] && ok "click_nav_gateway 在跑" || bad "click_nav_gateway 不在"

if pgrep -f "gz sim gui" >/dev/null 2>&1; then
  if wait_win "Gazebo Sim" 20; then
    ok "Gazebo 窗口在（GUI 模式）"
  else
    bad "gz sim gui 进程在但 20 s 内没有 Gazebo 窗口（GL 上下文没建出来）"
  fi
else
  warn "GUI 未开（headless 模式；要开窗用 HEADLESS=false bash rebuild_v11.sh）"
fi

# RViz 与 gz 是两套独立窗口，用户要的是"两个都看得见"，所以要分开判
if wait_proc "lib/rviz2/rviz2" 30; then
  if wait_win " - RViz" 30; then
    ok "RViz 窗口在"
  else
    bad "rviz2 进程在但 30 s 内没有 RViz 窗口"
  fi
else
  bad "rviz2 不在（这轮 rviz:=false，或启动时挂了）"
fi

# ---------- 2. 话题频率（并行测，避免串行 4×8 s）----------
echo "== 2. 话题频率 =="
TMP=$(mktemp -d)
hz () { timeout 8 ros2 topic hz --window 20 "$1" > "$TMP/$2" 2>&1; }
hz /clock            clock   &
hz /b2/odom          b2odom  &
# 羽流 0.42 Hz（每 2.4 s 一帧）：8 s 只能收到 2-3 条，而 plume_viz 又在
# +18 s 才起，8 s 窗口经常一条都收不到 —— 连续两轮假 FAIL。单独给 20 s。
hz_long () { timeout 20 ros2 topic hz --window 20 "$1" > "$TMP/$2" 2>&1; }
hz_long /plume/viz   plume   &
hz /b2/scan          scan    &
wait
rate () { awk -F'average rate: ' '/average rate/{r=$2} END{print (r==""?0:r)+0}' "$TMP/$1" 2>/dev/null; }

r=$(num "$(rate clock)")
[ "$(awk -v a="$r" 'BEGIN{print (a>50)}')" = "1" ] && ok "/clock  ${r} Hz" || bad "/clock  ${r} Hz（<50，gz 没在推进仿真钟）"

r=$(num "$(rate b2odom)")
[ "$(awk -v a="$r" 'BEGIN{print (a>5)}')" = "1" ] && ok "/b2/odom ${r} Hz" || bad "/b2/odom ${r} Hz（<5，桥或狗没起来）"

r=$(num "$(rate plume)")
[ "$(awk -v a="$r" 'BEGIN{print (a>0.3)}')" = "1" ] && ok "/plume/viz ${r} Hz" || bad "/plume/viz ${r} Hz（<0.3，羽流不出图）"

r=$(num "$(rate scan)")
if pgrep -f "gz sim gui" >/dev/null 2>&1; then
  [ "$(awk -v a="$r" 'BEGIN{print (a>1)}')" = "1" ] && ok "/b2/scan ${r} Hz" || bad "/b2/scan ${r} Hz（GUI 下 gpu_lidar 应出帧）"
else
  [ "$(awk -v a="$r" 'BEGIN{print (a>1)}')" = "1" ] && ok "/b2/scan ${r} Hz" \
    || warn "/b2/scan ${r} Hz —— headless 下 gpu_lidar 不出帧是已知现象，不是回归"
fi
rm -rf "$TMP"

# ---------- 3. 网关 / 三平台 ----------
echo "== 3. 网关 8765 / 三平台 8766-8768 =="
code=$(curl -s -m 3 -o /dev/null -w '%{http_code}' http://127.0.0.1:8765/ 2>/dev/null)
[ "$code" = "200" ] && ok "8765 主页 HTTP 200" || bad "8765 主页 HTTP ${code:-无响应}"

for p in 8766 8767 8768; do
  st=$(curl -s -m 3 "http://127.0.0.1:$p/api/status" 2>/dev/null | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
    print("%d %s" % (1 if d.get("ready") else 0, str(d.get("map_id", ""))[:12]))
except Exception:
    print("0 -")
' 2>/dev/null)
  set -- $st
  if [ "${1:-0}" = "1" ]; then
    ok "$p ready:true  map_id=${2:--}"
  else
    bad "$p ready 不是 true（HTTP 通但平台没就绪，或 JSON 解析失败）"
  fi
done

# ---------- 4. GADEN 服务 ----------
echo "== 4. 气体 / 风场（GADEN 真值服务） =="
# 探针点跟场景走：v4 用源格 (22.5,-19.5,0.5)，v8 用羽流内 (8,22,0.6)。
# 场景从启动日志的 GAS_PROV 行读，避免对 v4 起点误报"气体为 0"。
if grep -q "v4_gaden_1src" "$LOG" 2>/dev/null; then
  PX=22.5; PY=-19.5; PZ=0.5; PTAG="v4 源格"
else
  PX=8.0; PY=22.0; PZ=0.6; PTAG="v8 羽流内"
fi
out=$(timeout 12 ros2 service call /odor_value gaden_msgs/srv/GasPosition \
        "{x: [$PX], y: [$PY], z: [$PZ]}" 2>&1)
# concentration 是数组：按场景的气体数返回，取第一项（scene1.yaml 的顺序）
c=$(printf '%s' "$out" | grep -o 'concentration=\[[^]]*\]' | head -1 \
    | sed 's/concentration=\[//; s/\]//; s/,.*//; s/ //g')
if [ -z "$c" ]; then
  bad "/odor_value 无响应（gaden_player 没起？）"
elif [ "$(awk -v a="$(num "$c")" 'BEGIN{print (a>0.1)}')" = "1" ]; then
  ok "/odor_value($PX,$PY,$PZ) [$PTAG] = ${c} ppm"
else
  warn "/odor_value($PX,$PY,$PZ) [$PTAG] = ${c:-0} ppm —— 该点应在羽流内，为 0 要查场/时刻"
fi

wout=$(timeout 12 ros2 service call /wind_value gaden_msgs/srv/WindPosition \
        "{x: [8.0], y: [22.0], z: [0.6]}" 2>&1)
u=$(printf '%s' "$wout" | grep -o 'u=\[[^]]*\]' | head -1 | tr -d 'u=[]')
[ -n "$u" ] && ok "/wind_value u=$u" || bad "/wind_value 无响应"

# ---------- 5. 日志 ----------
echo "== 5. 日志（只查致命项，INFO 里的 error 字样不算） =="
if [ -f "$LOG" ]; then
  e=$(grep -cE "Traceback|Errno 98|Failed to create OpenGL|D3D12: Removing" "$LOG" 2>/dev/null); e=${e:-0}
  [ "$e" -eq 0 ] && ok "无 Traceback / Errno 98 / GL 崩" || {
    bad "$LOG 有 $e 条致命错误"
    grep -E "Traceback|Errno 98|Failed to create OpenGL|D3D12: Removing" "$LOG" | head -4
  }
else
  warn "$LOG 不存在（没走 rebuild_v11.sh？）"
fi

# ---------- 汇总 ----------
echo "===================================================="
echo "  FAIL=$FAIL   WARN=$WARN"
if [ "$FAIL" -eq 0 ]; then
  echo "  HEALTH: PASS$([ "$WARN" -gt 0 ] && echo "（有 $WARN 条警告，见上）")"
else
  echo "  HEALTH: FAIL（$FAIL 项）"
fi
exit "$FAIL"
