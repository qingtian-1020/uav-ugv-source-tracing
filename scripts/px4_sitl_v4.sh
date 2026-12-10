#!/bin/bash
# 启动 N 个 PX4 SITL x500 挂到已运行的 v4 world 上（前台常驻，Ctrl-C 收尾）
#
#   用法：  bash scripts/px4_sitl_v4.sh                # 1 架（实例 0）
#           bash scripts/px4_sitl_v4.sh --uavs 2       # 2 架（实例 0/1，对应 uav1/uav2）
#           bash scripts/px4_sitl_v4.sh --no-world     # world 已经起了，只挂 PX4
#           bash scripts/px4_sitl_v4.sh --world ~/uav_dog_plume/worlds/chemical_plant_v8_gz.world
#
#   不传 --world 时用 v4 的 world。传任意 .world 都行：脚本会先过
#   click_nav_v8.world_prep 补齐 PX4 必需的 air-pressure / magnetometer /
#   navsat 三个系统插件（纯几何 world 里 `<plugin>` 数为 0，不补的话
#   navsat 传感器根本不会实例化，PX4 永远解锁不了），world 名也从 SDF 里读。
#
# 起好之后另开终端：
#   ros2 launch click_nav_v8 click_nav_sim.launch.py uav_backend:=px4
# 或先单独验一架：
#   ~/mav_venv/bin/python scripts/uav_px4_offboard.py fly --alt 2 --dx 3 --hold 6
#
# ── 实例与端口（来自 PX4 ROMFS/init.d-posix/px4-rc.mavlink）─────────────────
#   实例 n 的 GCS 远端口 = 14550 + n   → 桥接节点 udpin:0.0.0.0:14550+n
#   实例 n 的 offboard 本地口 = 14580 + n
#   实例 n 的 sysid = n + 1
#   实例 n 的模型名 = x500_<n>
#
# ── 三个必须齐的东西（缺一个 PX4 就拒绝解锁，且现象很隐晦）──────────────────
#   1. world 里要有 gz-sim-air-pressure-system / magnetometer-system / navsat-system
#      —— gz-sim 8 把这三类传感器从 sensors-system 拆出来了，没有这些插件时
#         model.sdf 里写了 <sensor type="navsat"> 也不会被实例化，连话题都不存在。
#   2. XRCE agent（PX4 的 uxrce_dds_client 要连它，否则 /fmu/* 一条都没有）
#   3. MAVLink GCS 心跳（否则 "No connection to the GCS" 也挡住解锁）
set -o pipefail

DEPS="$HOME/uav_dog_plume/_deps"
RT="$DEPS/px4_runtime"
AGENT="$DEPS/agent_system_build/MicroXRCEAgent"
WORLD=${PX4_WORLD:-$HOME/uav_dog_plume/worlds/chemical_plant_v4_gz.world}
LOG=${PX4_LOG:-/tmp/px4_sitl.log}
WORLD_NAME=""          # 下面从 SDF 里读，不写死

START_WORLD=1
NUAV=1
POSE0="-4,-6,0.2"      # 实例 0 的出生点，实例 n 在此基础上 x+6n
while [ $# -gt 0 ]; do
  case "$1" in
    --no-world) START_WORLD=0 ;;
    --world) WORLD="$2"; shift ;;
    --world=*) WORLD="${1#*=}" ;;
    --pose) POSE0="$2"; shift ;;
    --pose=*) POSE0="${1#*=}" ;;
    --uavs) NUAV="$2"; shift ;;
    --uavs=*) NUAV="${1#*=}" ;;
  esac
  shift
done

if [ ! -x "$RT/bin/px4" ] || [ ! -x "$AGENT" ]; then
  echo "缺少 PX4 运行时或 XRCE agent：$DEPS" >&2
  exit 2
fi
if [ ! -f "$WORLD" ]; then
  echo "world 不存在：$WORLD" >&2
  exit 2
fi

# world 名与插件：交给 click_nav_v8.world_prep（与 launch 用的是同一份代码）。
# 它返回「补齐插件后的 world 路径」+「SDF 里的 <world name>」。纯几何 world
# 会在这里被补上 navsat / air-pressure / magnetometer，否则 PX4 拒解锁。
WINFO=$(python3 - "$WORLD" <<'PY'
import os, sys
base = os.path.expanduser("~/uav_dog_plume")
sys.path.insert(0, os.path.join(base, "ros2_ws", "src", "click_nav_v8"))
from click_nav_v8 import world_prep
path = world_prep.prepare(sys.argv[1])
print(path)
print(world_prep.inspect(path)["world_name"])
PY
)
WORLD=$(echo "$WINFO" | sed -n 1p)
WORLD_NAME=$(echo "$WINFO" | sed -n 2p)
if [ -z "$WORLD_NAME" ]; then
  echo "解析不出 world 名：$WORLD" >&2
  exit 2
fi
echo "[0/3] world=$WORLD  name=$WORLD_NAME"

source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$HOME/uav_dog_plume/models:$RT/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$RT/plugins"
: > "$LOG"

if [ "$START_WORLD" = "1" ]; then
  if gz service -l 2>/dev/null | grep -q "/world/$WORLD_NAME/scene/info"; then
    echo "[1/3] world 已在运行，跳过"
  else
    echo "[1/3] 起 $WORLD_NAME"
    setsid gz sim -r -s -v 1 --headless-rendering "$WORLD" >> "$LOG" 2>&1 &
    for i in $(seq 1 30); do
      gz service -l 2>/dev/null | grep -q "/world/$WORLD_NAME/scene/info" && { echo "      ready ${i}s"; break; }
      sleep 1
    done
  fi
else
  echo "[1/3] --no-world，复用现有 world"
fi

echo "[2/3] 起 XRCE agent (udp4:8888)"
LD_LIBRARY_PATH="$DEPS/agent_system_build" "$AGENT" udp4 -p 8888 >> "$LOG" 2>&1 &
AGENT_PID=$!

ROOTFSES=""
PX4_PIDS=""

cleanup() {
  echo
  echo "收尾：kill PX4 / agent / world"
  for p in $PX4_PIDS; do kill -9 "$p" 2>/dev/null; done
  kill -9 "$AGENT_PID" 2>/dev/null
  for p in $(pgrep -f "gz sim"); do kill -9 "$p" 2>/dev/null; done
  for d in $ROOTFSES; do rm -rf "$d"; done
}
trap cleanup EXIT INT TERM

echo "[3/3] 起 $NUAV 个 PX4 实例"
for n in $(seq 0 $((NUAV - 1))); do
  # 每个实例单独一份 rootfs，避免多个 px4 抢同一个 parameters.bson / dataman
  ROOTFS=$(mktemp -d "/tmp/px4_rootfs${n}.XXXXXX")
  cp -a "$RT/rootfs/etc" "$ROOTFS/"
  ROOTFSES="$ROOTFSES $ROOTFS"

  # 出生点错开 6 m，别让两架叠在一起。基准点由 --pose 给（默认 v4 的 -4,-6）。
  POSE=$(echo "$POSE0" | awk -F, -v n="$n" \
         '{printf "%g,%s,%s,0,0,0", $1 + n * 6, $2, ($3 == "" ? 0.2 : $3)}')

  # 注意：`&` 必须作用在**子 shell 本身**上，不能写成 `( ... px4 & )`。
  # 后者会让 px4 变成孤儿进程，主脚本拿到的 pid 不是自己的子进程，
  # 末尾的 `wait $pid` 会立刻返回 127 → 脚本走到结尾 → EXIT trap 把 PX4 全杀了。
  # 现象极具迷惑性：起 30 s 时一切正常，之后模型和话题一起消失。
  (
    cd "$ROOTFS" || exit 2
    exec env \
      PX4_GZ_MODELS="$RT/models" \
      PX4_GZ_WORLDS="$(dirname "$WORLD"):$HOME/uav_dog_plume/worlds" \
      PX4_GZ_PLUGINS="$RT/plugins" \
      PX4_GZ_SERVER_CONFIG="$RT/server.config" \
      PX4_GZ_STANDALONE=1 \
      PX4_GZ_WORLD="$WORLD_NAME" \
      PX4_SIM_MODEL=gz_x500 \
      PX4_SYS_AUTOSTART=4001 \
      PX4_GZ_MODEL_POSE="$POSE" \
      "$RT/bin/px4" -i "$n" -d
  ) >> "$LOG" 2>&1 &
  PX4_PIDS="$PX4_PIDS $!"
  echo "      实例 $n: pose=$POSE  GCS=14550+$n  model=x500_$n  sysid=$((n + 1))"
  sleep 2
done

sleep 30
echo "--- PX4 就绪检查 ---"
# 以端口为准，不要依赖 "Ready for takeoff"：standalone + gz 模式下
# 这行在部分组合里不打印（实测双实例 240 s 内一次都没出现，但飞机是好的）。
for n in $(seq 0 $((NUAV - 1))); do
  if ss -lun 2>/dev/null | grep -qE ":1857${n}[[:space:]]"; then
    echo "  实例 $n: 就绪（GCS 1857$n / offboard 1458$n / 桥接用 1454$n）"
  else
    echo "  实例 $n: 未就绪（端口 1857$n 没起）"
  fi
done
grep -E "Preflight Fail|ERROR" "$LOG" | tail -5
echo "--- 日志：$LOG ---"
if [ "$NUAV" = "1" ]; then
  echo "现在可以另开终端跑： ~/mav_venv/bin/python scripts/uav_px4_offboard.py fly --alt 2 --dx 3 --hold 6"
else
  echo "现在可以另开终端跑： ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4 uav_backend:=px4"
fi

# 等所有实例退出
for p in $PX4_PIDS; do wait "$p" 2>/dev/null; done
