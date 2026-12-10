#!/bin/bash
# _tests/verify_all.sh —— 一条命令跑全链路验证
#
# 链路：启动/复用场景 → 基础体检(health_check.sh) → 功能验证(verify_all.py)
#       功能验证覆盖：网页网关 → RViz → Gazebo → 三台读数 → 运动 → 批量采样
#
# 用法：
#   bash _tests/verify_all.sh                 # 默认 v4，跑完保持场景运行
#   bash _tests/verify_all.sh v8              # v8 场景
#   bash _tests/verify_all.sh v4 --stop       # 跑完自动关掉 gz/RViz/节点
#   bash _tests/verify_all.sh v4 --skip-motion
#   bash _tests/verify_all.sh v4 --no-health  # 跳过基础体检（约省 40 s）
#
# 退出码：0 = 全通过；1 = 有失败项（失败明细见输出）
set +u
BASE=${UAV_DOG_BASE:-/home/cdb/uav_dog_plume}
SCENE=v4
STOP=0
SKIP_HEALTH=0
PASSTHRU=()

for a in "$@"; do
  case "$a" in
    v4|v8)      SCENE=$a ;;
    --stop)     STOP=1 ;;
    --no-health) SKIP_HEALTH=1 ;;
    *)          PASSTHRU+=("$a") ;;
  esac
done

export UAV_DOG_BASE=$BASE
export DISPLAY=${DISPLAY:-:0}
export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}
export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
export LIBGL_ALWAYS_SOFTWARE=0

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash" 2>/dev/null
source "$BASE/ros2_ws/install/setup.bash"

gw_up () { curl -s -m 2 -o /dev/null -w '%{http_code}' http://127.0.0.1:8765/ 2>/dev/null | grep -q 200; }
all_ready () {
  local p
  for p in 8766 8767 8768; do
    curl -s -m 2 "http://127.0.0.1:$p/api/status" 2>/dev/null \
      | python3 -c 'import json,sys; sys.exit(0 if json.load(sys.stdin).get("ready") else 1)' 2>/dev/null || return 1
  done
  return 0
}

echo "===================================================================="
echo " 全链路验证  scene=$SCENE  base=$BASE"
echo "===================================================================="

if ! gw_up; then
  echo "== 场景没在跑，先启动 $SCENE（约 40-90 s） =="
  bash "$HOME/fusion_stage/start_scene.sh" "$SCENE" || { echo "!! 启动失败，看 $HOME/fusion_stage/v11_run.log"; exit 2; }
else
  echo "== 复用已在跑的场景 =="
fi

for i in $(seq 1 90); do
  all_ready && break
  sleep 1
done
if ! all_ready; then
  echo "!! 三平台 90 s 内没有全部 ready，仍继续验证（会看到具体原因）"
fi

HC=0
if [ "$SKIP_HEALTH" = "0" ]; then
  echo ""
  echo "############ 第一段：基础体检（进程/频率/端口/真值服务/日志） ############"
  bash "$BASE/_tests/health_check.sh"
  HC=$?
  echo "---- health_check 退出码 = $HC（0 为通过） ----"
fi

echo ""
echo "############ 第二段：功能验证（网页→RViz→Gazebo→读数→运动→采样） ############"
python3 "$BASE/_tests/verify_all.py" --scene "$SCENE" ${PASSTHRU[@]+"${PASSTHRU[@]}"}
PY=$?
echo "---- verify_all 退出码 = $PY（失败项数） ----"

echo ""
echo "===================================================================="
if [ "$HC" = "0" ] && [ "$PY" = "0" ]; then
  echo " 全链路：PASS"
  RC=0
else
  echo " 全链路：FAIL（体检失败 $HC 项，功能失败 $PY 项）"
  RC=1
fi
if [ "$STOP" = "1" ]; then
  echo " 收尾：关闭 gz / RViz / 三个节点"
  bash "$BASE/_tests/stop_all.sh"
else
  echo " 场景保持运行；要关掉执行： bash $BASE/_tests/stop_all.sh"
fi
echo "===================================================================="
exit $RC
