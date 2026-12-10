#!/bin/bash
# 与 map_smoke.sh 相同，但 **不 headless**（gz 图形界面开）。
# 原因：/b2/scan 与 /b2/points 是 GPU 雷达，headless 下拿不到渲染结果，
# beams 恒为 0；要证明"在线建图真的扫到了东西"必须让 gz 出图。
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

LOG=/tmp/map_smoke_gui.log
: > "$LOG"
ros2 launch click_nav_v8 click_nav_sim.launch.py \
  headless:=false rviz:=false sensors:=false gas:=false plume:=false \
  buildings:=false slam:=true > "$LOG" 2>&1 &

for i in $(seq 1 70); do
  grep -q CLICK_NAV_READY "$LOG" && break
  sleep 1
done
# 再多等 25 s：让狗落地站稳、雷达出帧、scan_mapper 攒够波束
sleep 25

echo "===== 雷达有没有出数 ====="
timeout 8 ros2 topic echo /b2/scan --once --field ranges 2>/dev/null | head -c 160
echo
echo "===== scan_mapper 统计 ====="
timeout 6 ros2 topic echo /click_nav/slam_stats --once 2>/dev/null | head -12

echo "===== 落盘 meta ====="
D=$(ls -1d /home/cdb/.ros/click_nav_artifacts/slam/*/ 2>/dev/null | sort | tail -1)
echo "latest=$D"
python3 - "$D" <<'PY'
import json, sys, pathlib
d = pathlib.Path(sys.argv[1]); mf = d / "slam_2d_meta.json"
if mf.exists():
    m = json.loads(mf.read_text())
    for k in ("save_reason","shape","scene","reference_map_id","beams","hits",
              "free_cells","occ_cells","unknown_cells","voxels","agree_with_repo_grid"):
        print(f"  {k:22} {m.get(k)}")
else:
    print("  !! 没有 slam_2d_meta.json")
PY
ls -l "$D" 2>/dev/null | tail -5

echo "===== 异常 ====="
grep -E "Traceback|SLAM_SAVE_FAILED" "$LOG" | head -5

bash _tests/stop_all.sh | tail -2
