#!/usr/bin/env bash
# shoot.sh -- 在运行中的仿真里临时放一台相机，拍一张 PNG，然后把相机删掉。
#
#   ./shoot.sh <x> <y> <z> <pitch> <yaw> <输出.png>
#
# 例（站在 (40.5,0.5)、1.6 m 高，朝 +x+y 斜看地面的狗）：
#   ./shoot.sh 40.5 0.5 1.6 0.345 0.785 /tmp/dog.png
#
# 角度单位是弧度。**pitch 正值朝下**（SDF/ROS 约定：绕 y 轴正转把 +x 压向 -z），
# 一开始我用负值拍出来全是天空，别再踩。
#
# 需要：仿真带 --headless-rendering 启动（本项目默认就是），否则相机拍不到东西。
# 注意：不能开 `set -u`——ROS 的 setup.bash 会引用未定义变量（AMENT_TRACE_SETUP_FILES），
# 一开 -u 就直接退出。
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="${UAV_DOG_BASE:-$HOME/uav_dog_plume}"
WORLD="${WORLD_NAME:-chemical_plant}"

X=${1:?x}; Y=${2:?y}; Z=${3:?z}; PITCH=${4:?pitch}; YAW=${5:?yaw}; OUT=${6:?输出路径}

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$BASE/ros2_ws/install/setup.bash"
export UAV_DOG_BASE="$BASE"

SDF=/tmp/inspect_cam_$$.sdf
sed "s|<pose>0 0 0 0 -0.345 0.785</pose>|<pose>0 0 0 0 $PITCH $YAW</pose>|" \
    "$HERE/inspect_cam.sdf" > "$SDF"

# 同名实体可能存在（上次异常退出），先删；不存在也没关系
gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity \
   --reptype gz.msgs.Boolean --timeout 3000 \
   --req 'name: "inspect_cam", type: 2' >/dev/null 2>&1 || true

ros2 run ros_gz_sim create -world "$WORLD" -file "$SDF" -name inspect_cam \
   -x "$X" -y "$Y" -z "$Z" >/dev/null 2>&1

sleep 3
python3 "$HERE/grab_frame.py" /inspect_cam/image "$OUT" 25

# 拍完就撤，别在世界里留垃圾
gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity \
   --reptype gz.msgs.Boolean --timeout 3000 \
   --req 'name: "inspect_cam", type: 2' >/dev/null 2>&1 || true
rm -f "$SDF"
echo "done -> $OUT"
