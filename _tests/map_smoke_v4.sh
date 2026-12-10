#!/bin/bash
# v4 场景冒烟：验证 v4 地图从 share 加载、契约通过、scan_mapper 用 v4 的 meta。
set +u
cd /home/cdb/uav_dog_plume || exit 1
bash _tests/stop_all.sh >/dev/null 2>&1

source /opt/ros/jazzy/setup.bash
source /home/cdb/uav_dog_plume/gaden_ws/install/setup.bash
source /home/cdb/uav_dog_plume/ros2_ws/install/setup.bash
export UAV_DOG_BASE=/home/cdb/uav_dog_plume
export DISPLAY=:0
export WAYLAND_DISPLAY=wayland-0
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_SOFTWARE=0

LOG=/tmp/map_smoke_v4.log
: > "$LOG"
ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4 \
  headless:=false rviz:=false sensors:=false gas:=false plume:=false \
  buildings:=false slam:=true > "$LOG" 2>&1 &

for i in $(seq 1 70); do
  grep -q CLICK_NAV_READY "$LOG" && break
  sleep 1
done
sleep 20

echo "===== 启动日志 ====="
grep -E "CLICK_NAV_READY|MAP_(WARN|FATAL)|SLAM_READY|SLAM_SAVE" "$LOG" | head -12

echo "===== 建图统计 ====="
timeout 6 ros2 topic echo /click_nav/slam_stats --once 2>/dev/null | head -6

echo "===== 落盘 meta ====="
D=$(ls -1d /home/cdb/.ros/click_nav_artifacts/slam/*/ 2>/dev/null | sort | tail -1)
echo "latest=$D"
python3 - "$D" <<'PY'
import json, sys, pathlib
d = pathlib.Path(sys.argv[1]); mf = d / "slam_2d_meta.json"
if mf.exists():
    m = json.loads(mf.read_text())
    for k in ("save_reason","shape","scene","reference_map_id","reference_shape",
              "beams","hits","free_cells","occ_cells","agree_with_repo_grid"):
        print(f"  {k:22} {m.get(k)}")
else:
    print("  !! 没有 slam_2d_meta.json")
PY

echo "===== 异常 ====="
grep -E "Traceback|SLAM_SAVE_FAILED|MAP_FATAL" "$LOG" | head -5
bash _tests/stop_all.sh | tail -2
