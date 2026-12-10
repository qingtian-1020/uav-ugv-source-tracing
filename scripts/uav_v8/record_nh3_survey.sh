#!/usr/bin/env bash
# record_nh3_survey.sh -- 录一条真实飞行轨迹（NH3 罐区横穿 + H2S 西侧扩散区），
# 产出 plume_export_v8/track_uav.csv。
#
# 为什么这么选航线（重要，别再凭印象改）：
#   三个源实测落点：H2S (24,25,0.9) 在联合车间内部；NH3 (26,93.2,4.5) 在罐区上方
#   悬空；SO2 (62.2,34.6,1.6) 在中试车间内部。按 occ==0 空域掩膜统计，H2S 的
#   >5ppm 体积 90% 在厂房里，飞不进去；NH3 在 z=5 的罐区上方是**唯一**干净可飞
#   且有 100ppm 级信号的羽流。所以本条轨迹主打 NH3 横穿，末尾顺带切一段 H2S
#   西侧低浓度扩散区（1-5ppm 档），用来验证 LOD 附近的量测行为。
#
# 横穿而非顺风：横风向剖面才是可辨识信息（顺风飞只会在同一 streamwise 位置
# 重复采样，STE 沿下风脊滑动）。
# 注意：不能开 set -u —— /opt/ros/jazzy/setup.bash 会读 AMENT_TRACE_SETUP_FILES
# 等未定义变量，-u 会让 source 直接失败（本脚本踩过一次）。
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/ros2_ws/install/setup.bash"
cd "$HOME/uav_dog_plume" || exit 1

export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_SOFTWARE=0

OUT="$HOME/uav_dog_plume/plume_export_v8/track_uav.csv"

ros2 launch plume_bringup uav_gas_v8.launch.py headless:=true rviz:=false \
    dashboard:=false ste:=false series:=false > /tmp/rec_launch.log 2>&1 &
LP=$!
echo "[rec] launch pid=$LP 等待世界与 GADEN 就绪 ..."
sleep 30

ros2 run plume_bringup gas_track_recorder --ros-args \
    -p robot:=uav -p out_csv:="$OUT" > /tmp/rec_csv.log 2>&1 &
RP=$!
sleep 3

fly () {  # fly <x,y> <alt> <dwell> <tag>
    echo "[rec] $(date +%H:%M:%S) -> $4  target=$1  alt=$2  dwell=$3"
    ros2 run plume_bringup fly_to --ros-args \
        -p target:="$1" -p altitude:="$2" -p dwell:="$3" -p speed:=1.2 \
        -p abort_after:=90.0 > /tmp/rec_fly_$4.log 2>&1
    if [ "$?" -ne 0 ]; then
        echo "[rec] !! $4 失败（撞墙或超时），立即中止任务"
        exit 2
    fi
}

# --- 1. 迁到罐区南缘（气缸清洗，进入 NH3 航段起点） ---
fly "22,88" 5.0 8  t0

# --- 2. NH3 横穿：z=5.0, y=94, x 22<->36 往返三趟 ---
#     实测 z=4.5 层 x=28-29 是射流轴（>500ppm 饱和），两侧 4m 内落到 1-100ppm
fly "22,94" 5.0 7  n1a
fly "36,94" 5.0 10 n1b
fly "22,94" 5.0 10 n2a
fly "36,94" 5.0 10 n2b
fly "22,94" 5.0 10 n3a
fly "36,94" 5.0 10 n3b

# --- 3. H2S 联合车间北侧扩散区（1-5ppm 档）---
#     实测 H2S 实体只存在到 z<=2；z>=3 的北侧是干净的。而且 y<=51.5 是车间
#     实体，把航点设进 (20,46) 会让飞机顶在北墙上永远到不了（11-07 实测挂了
#     9 分钟，这才补了 abort_after + 卡死检测）。
fly "20,62" 1.8 12 h1
fly "26,58" 1.8 12 h2
fly "18,56" 1.8 12 h3

# --- 4. 收尾悬停，让最后一段滞后响应落地 ---
fly "22,60" 1.8 15 end

kill -INT "$RP" 2>/dev/null
sleep 2
kill -INT "$LP" 2>/dev/null
sleep 3
kill -9 "$LP" 2>/dev/null

echo "[rec] CSV:"
wc -l "$OUT" 2>/dev/null || echo "[rec] 没有生成 CSV"
head -3 "$OUT" 2>/dev/null
echo "[rec] 非零行数（任一列 > 0.01）:"
awk -F, 'NR>1 && ($5>0.01 || $6>0.01 || $7>0.01) {n++} END {print n+0}' "$OUT" 2>/dev/null
