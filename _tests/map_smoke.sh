#!/bin/bash
# 地图治理冒烟：起一轮 v8（headless、无 rviz/gas/sensors/plume），
# 只看三件事：①click_nav_node 的契约校验与 guard 计数 ②scan_mapper 起没起
# ③产物是不是落在 v8 的 340x340 框架里（reference_map_id 必须是 v8 的）。
set +u
cd /home/cdb/uav_dog_plume || exit 1
bash _tests/stop_all.sh >/dev/null 2>&1

source /opt/ros/jazzy/setup.bash
source /home/cdb/uav_dog_plume/gaden_ws/install/setup.bash
source /home/cdb/uav_dog_plume/ros2_ws/install/setup.bash
export UAV_DOG_BASE=/home/cdb/uav_dog_plume

LOG=/tmp/map_smoke.log
: > "$LOG"
ros2 launch click_nav_v8 click_nav_sim.launch.py \
  headless:=true rviz:=false sensors:=false gas:=false plume:=false \
  buildings:=false slam:=true > "$LOG" 2>&1 &

for i in $(seq 1 80); do
  grep -q CLICK_NAV_READY "$LOG" && break
  sleep 1
done
sleep 8

echo "===== 启动日志（地图相关） ====="
grep -E "CLICK_NAV_READY|MAP_(WARN|FATAL)|SLAM_READY|SLAM_SAVE|SLAM_SAVE_FAILED|地图契约" "$LOG" | head -20

echo "===== 建图产物 ====="
D=$(ls -1d /home/cdb/.ros/click_nav_artifacts/slam/*/ 2>/dev/null | sort | tail -1)
echo "latest=$D"
if [ -n "$D" ]; then
  ls -l "$D"
  python3 - "$D" <<'PY'
import json, sys, pathlib
d = pathlib.Path(sys.argv[1])
mf = d / "slam_2d_meta.json"
if mf.exists():
    m = json.loads(mf.read_text())
    for k in ("save_reason", "shape", "cell_m", "origin", "scene",
              "reference_map_id", "reference_shape", "max_range_m",
              "beams", "hits", "free_cells", "occ_cells", "unknown_cells",
              "voxels", "agree_with_repo_grid"):
        print(f"  {k:22} {m.get(k)}")
else:
    print("  !! 没有 slam_2d_meta.json")
PY
fi

echo "===== 全部告警/异常 ====="
grep -E "Traceback|Error|error|FAIL" "$LOG" | grep -v "^\[INFO\]" | head -8

bash _tests/stop_all.sh | tail -2
