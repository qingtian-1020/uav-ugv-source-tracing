#!/bin/bash
# 多智能体 2D 查看器回放验证
#   ./run_replay3.sh          # 默认 210 s
#   ./run_replay3.sh 90       # 短跑 90 s
#
# 组成：gaden_player（只为提供 /odor_value 让双切片地图有东西画）
#     + 3 个 ste_estimator（真算 sigma，不是编的）
#     + agent_replay.py（把 track_uav.csv 切成 3 段当 3 个智能体）
#     + plume_dashboard（多智能体版式 + 真值/量测滚动折线）
#
# 注意不要加 set -u：ROS 的 setup.bash 里有未定义变量，会被判为错误。
# 整段是前台阻塞（sleep $DUR），所以调用方 wsl.exe 会一直等到结束，
# 不会踩「后台任务约 120 s 被掐」的坑。

ROOT=/home/cdb/uav_dog_plume
DUR=${1:-210}
CSV=$ROOT/plume_export_v8/track_uav.csv
OUT=$ROOT/dashboards/multi
PROJ=$ROOT/gaden_projects/plant_100m_v8/environment_configurations/config1

# 三个重叠窗口：0-240 全几何 / 30-150 单条横扫 / 150-240 单条斜线
WINDOWS="uav1:0:240;uav2:30:150;uav3:150:240"
# name:label:odom:gas:ste:color:meas
AGENTS="uav1:UAV-1:/uav1/odom:/plume/uav1/gas_ppm:/ste/uav1:amber:/plume/uav1/gas_meas"
AGENTS="$AGENTS;uav2:UAV-2:/uav2/odom:/plume/uav2/gas_ppm:/ste/uav2:magenta:/plume/uav2/gas_meas"
AGENTS="$AGENTS;uav3:UAV-3:/uav3/odom:/plume/uav3/gas_ppm:/ste/uav3:cyan:/plume/uav3/gas_meas"

source /opt/ros/jazzy/setup.bash
source "$ROOT/gaden_ws/install/setup.bash"
source "$ROOT/ros2_ws/install/setup.bash"
export DISPLAY="${DISPLAY:-:0}"

mkdir -p "$OUT"
rm -rf "$OUT/frames"
mkdir -p "$OUT/frames"

PIDS=""
cleanup () {
    echo "[replay] stopping..."
    for p in $PIDS; do kill -TERM "$p" 2>/dev/null; done
    sleep 2
    for p in $PIDS; do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT INT TERM

# ---- 1. 气体场服务 ----
ros2 run gaden_player player --ros-args \
    -p projectPath:="$PROJ" -p playbackID:=scene1 -p player_freq:=0.5 \
    > /tmp/rp_player.log 2>&1 &
PIDS="$PIDS $!"
echo "[replay] player started, waiting 6 s"
sleep 6

# ---- 2. 三个 STE ----
# corr_dist 2.0->0.8 / corr_max_gap 20->2：默认值下 240 s 只更新约 12 次，
# sigma 会三家一起贴在先验 27.7 m 不分化，演示就失败。这是演示调参，
# 不是物理默认值。forget_tau 防 pingpong 第二遍让 sigma 伪收缩。
i=1
while [ $i -le 3 ]; do
    ros2 run plume_bringup ste_estimator --ros-args \
        -r __node:=ste_uav$i \
        -p topic_prefix:=/ste/uav$i \
        -p gas_topic:=/plume/uav$i/gas_ppm \
        -p pose_topic:=/plume/uav$i/pose \
        -p wind_topic:=/plume/uav$i/wind \
        -p species:=auto -p seed:=$((i * 10 + 7)) -p rate:=1.0 \
        -p n_particles:=600 -p show_truth:=false \
        -p lod_ppm:=1.0 -p range_max:=100.0 -p logQ_max:=9.0 \
        -p forget_tau:=180.0 -p corr_dist:=0.8 -p corr_max_gap:=2.0 \
        > /tmp/rp_ste$i.log 2>&1 &
    PIDS="$PIDS $!"
    i=$((i + 1))
done
echo "[replay] 3 STE started, waiting 3 s"
sleep 3

# ---- 3. 回放 ----
python3 "$ROOT/scripts/uav_v8/agent_replay.py" --ros-args \
    -p csv:="$CSV" -p windows:="$WINDOWS" \
    -p wind_floor:=1.0 -p start_delay:=2.0 -p speed:=1.0 \
    > /tmp/rp_replay.log 2>&1 &
PIDS="$PIDS $!"

# ---- 4. 2D 查看器 ----
# 坑1：声明为 DOUBLE 的参数如果写成 8000 / 88 / 120（不带小数点），ROS 2 会按
# INTEGER 解析，直接抛 InvalidParameterTypeException: expecting type 'DOUBLE'。
# 所以下面所有浮点参数一律带 .0。
# 坑2：Tk 定时器是「回调返回后才重新计时」，所以真实周期 = 1000/rate + 单帧耗时。
# 实测单帧 0.44 s，rate=1.0 时真实周期 1.44 s，再叠加 series_every=2.0 的整周期
# 取整会掉到 2.9 s 一帧。rate=2.0 让刷新回到约 1 Hz，出帧约 1.9 s 一张。
# sweep_every=2 让服务查询减半（地图 1.9 s 一跳，曲线仍每帧动）。
ros2 run plume_bringup plume_dashboard --ros-args \
    -p agents:="$AGENTS" \
    -p slices:=0.5,4.5 -p step:=2.5 -p rate:=2.0 -p log_max:=8000.0 \
    -p history:=1200 -p gas_window:=120.0 -p series_every:=2.0 \
    -p sweep_every:=2 -p fig_dpi:=88.0 -p snapshot_dir:="$OUT" \
    > /tmp/rp_dash.log 2>&1 &
PIDS="$PIDS $!"

echo "[replay] running ${DUR}s ..."
sleep "$DUR"

echo "===== replay log ====="
tail -8 /tmp/rp_replay.log
echo "===== dashboard log (head) ====="
head -8 /tmp/rp_dash.log
echo "===== frames ====="
ls "$OUT/frames" | wc -l
ls -l "$OUT/plume_slice_latest.png"
