#!/bin/bash
# _tests/plume_ctl.sh —— 运行期开关 RViz 里的气体云团（plume_viz）
#
# 用法：
#   bash _tests/plume_ctl.sh status          # 服务是否就绪 + 进程 + 发布者
#   bash _tests/plume_ctl.sh off             # 关云团（走服务，不杀进程，秒开秒关）
#   bash _tests/plume_ctl.sh on              # 开云团
#   bash _tests/plume_ctl.sh off --hard      # 硬关：杀进程（服务不可用时才需要）
#   bash _tests/plume_ctl.sh on v8           # 服务不在时按场景手动拉起
#
# 两种关法的区别
#   off       调 /plume_viz/set_enabled(false)。节点还在，只是停发 MarkerArray
#             并补一条 DELETEALL；再 on 立刻恢复，不用等节点重新连 GADEN。
#   off --hard 杀进程。只有老版本节点（没有服务）或需要彻底回收内存时才用。
#
# 注意：这里只控制**可视化节点**。浓度场的播放器是 gaden_player，
# 它没有暂停服务，只能靠 launch 的 gas:=false 在启动时不拉起，或者重启场景。
set +u
BASE=${UAV_DOG_BASE:-/home/cdb/uav_dog_plume}
SHARE=$BASE/ros2_ws/install/click_nav_v8/share/click_nav_v8
LOG=${V11_LOG:-/home/cdb/fusion_stage/v11_run.log}
ACTION=${1:-status}
SCENE=${2:-}
HARD=${3:-}
PATTERN="lib/click_nav_v8/plume_viz"
SVC=/plume_viz/set_enabled

if [ -z "$SCENE" ] || [ "$SCENE" = "--hard" ]; then
  SCENE=$(grep -o "场景: v[48]" "$LOG" 2>/dev/null | tail -1 | sed 's/场景: //')
fi
[ -z "$SCENE" ] && SCENE=v4

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash" 2>/dev/null
source "$BASE/ros2_ws/install/setup.bash"
export UAV_DOG_BASE=$BASE

case "$SCENE" in
  v4)
    LAYERS=0.5,1.5,2.5,3.5; CMIN=0.2; CMAX=2000
    BX_MIN=-48; BX_MAX=48; BY_MIN=-38; BY_MAX=38
    GSCENE="$BASE/gaden_projects/plant_v4/environment_configurations/config1/scenes/scene1.yaml"
    SCEN=v4_gaden_1src
    META="$SHARE/config/static_navigation_map_v4.json"
    ;;
  v8)
    LAYERS=0.9,2.5,4.5,7.0; CMIN=0.2; CMAX=3000
    BX_MIN=2; BX_MAX=98; BY_MIN=2; BY_MAX=98
    GSCENE="$BASE/gaden_projects/plant_100m_v8/environment_configurations/config1/scenes/scene1.yaml"
    SCEN=v8_gaden_3src
    META="$SHARE/config/static_navigation_map_v8.json"
    ;;
  *) echo "!! 未知场景 $SCENE（v4|v8）"; exit 2 ;;
esac

pids () { pgrep -f "$PATTERN" 2>/dev/null; }

# 服务可用 = 节点在跑且是新版本。用 service list 判断比问一次 false 再问 true 安全。
svc_ready () {
  timeout 6 ros2 service list 2>/dev/null | grep -qx "$SVC"
}

set_enabled () {   # $1 = true|false
  local out
  # ros2 service call 的输出是多行，最后一行是空行；必须整段匹配，
  # 用 tail -1 会永远拿到空串，看起来像"调用失败"。
  out=$(timeout 10 ros2 service call "$SVC" std_srvs/srv/SetBool "{data: $1}" 2>&1)
  case "$out" in
    *success=True*) return 0 ;;
    *) echo "  服务调用返回：$(echo "$out" | tr '\n' ' ' | tail -c 160)"; return 1 ;;
  esac
}

start_node () {
  # 节点名加 _manual，避免和 launch 里那个重名（重名时两个都会发 Marker，云团会闪）
  setsid nohup ros2 run click_nav_v8 plume_viz \
    --root "$BASE" --share "$SHARE" --topic /plume/viz \
    --source gaden --odor-service /odor_value \
    --gaden-scene "$GSCENE" --gas-scenario "$SCEN" --map-meta "$META" \
    --layers "$LAYERS" --cmin "$CMIN" --cmax "$CMAX" \
    --x-min "$BX_MIN" --x-max "$BX_MAX" --y-min "$BY_MIN" --y-max "$BY_MAX" \
    --ros-args -r __node:=plume_viz_manual -p use_sim_time:=true \
    > /tmp/plume_viz_manual.log 2>&1 &
  sleep 6
  if [ -n "$(pids)" ]; then
    echo "已启动（场景 $SCENE，层 $LAYERS），日志 /tmp/plume_viz_manual.log"
  else
    echo "!! 没起来，看 /tmp/plume_viz_manual.log"; tail -8 /tmp/plume_viz_manual.log
    return 1
  fi
}

case "$ACTION" in
  status)
    P=$(pids | tr '\n' ' ')
    if [ -n "$P" ]; then echo "plume_viz 进程: $P"; else echo "plume_viz 进程: 无"; fi
    if svc_ready; then echo "开关服务: $SVC 就绪"; else echo "开关服务: 不可用（老版本节点？）"; fi
    echo -n "/plume/viz 发布者: "
    timeout 6 ros2 topic info /plume/viz --verbose 2>/dev/null \
      | awk -F': ' '/Publisher count/{print $2}' | head -1
    ;;

  off)
    if [ "$HARD" = "--hard" ]; then
      P=$(pids)
      if [ -z "$P" ]; then echo "已经关着了"; exit 0; fi
      echo "硬关（杀进程）: $P"
      kill -TERM $P 2>/dev/null
      for i in 1 2 3 4 5; do sleep 0.4; [ -z "$(pids)" ] && break; done
      R=$(pids)
      [ -n "$R" ] && { echo "TERM 没退，强杀: $R"; kill -9 $R 2>/dev/null; }
      echo "已关（导航、读数、gz 都不受影响）"
      exit 0
    fi
    if svc_ready; then
      if set_enabled false; then echo "云团已隐藏（服务），再 on 立刻恢复"; else exit 1; fi
    elif [ -n "$(pids)" ]; then
      echo "服务不可用，退回硬关"
      exec bash "$0" off "$SCENE" --hard
    else
      echo "已经关着了"
    fi
    ;;

  on)
    if svc_ready; then
      if set_enabled true; then echo "云团已显示（服务）"; else exit 1; fi
      exit 0
    fi
    if [ -n "$(pids)" ]; then
      echo "进程在但没有服务（旧版本节点），需要 off --hard 后重新 on"
      exit 1
    fi
    start_node
    ;;

  *) echo "用法: $0 {status|off|on} [v4|v8] [--hard]"; exit 2 ;;
esac
