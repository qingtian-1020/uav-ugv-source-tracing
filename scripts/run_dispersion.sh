#!/bin/bash
# ---------------------------------------------------------------------------
# One-shot gas-dispersion pipeline: geometry -> occupancy -> plume -> images.
#
#   ./run_dispersion.sh            full run, 300 s of physical time
#   ./run_dispersion.sh 120        shorter (faster, less mature plume)
#   ./run_dispersion.sh 300 skip   reuse the existing occupancy grid / wind field
#
# Stages and measured cost on a 16 GB / 8-core WSL2 box:
#   build project tree       ~0.5 s
#   preprocessing            0.3 s     (300 000 cells + 300 000 wind samples)
#   filament sim, 2 sources  68 s + 8 s
#   scene loop rewrite       0.1 s
#   player + export + plots  ~25 s (6 snapshots)
# ---------------------------------------------------------------------------
set +u
BASE=$HOME/uav_dog_plume
SIM_TIME=${1:-300}
MODE=${2:-full}
CFG=$BASE/gaden_projects/plant_100m/environment_configurations/config1

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

echo "=============================================================="
echo " 1/5  project tree"
echo "=============================================================="
python3 "$BASE/scripts/make_gaden_project.py" | tail -6

if [ "$MODE" != "skip" ]; then
    echo
    echo "=============================================================="
    echo " 2/5  preprocessing (STL + wind CSV -> occupancy + wind/)"
    echo "=============================================================="
    rm -f "$CFG/OccupancyGrid3D.csv"
    rm -rf "$CFG/wind"
    bash "$BASE/scripts/_gaden_pipeline.sh" preprocess 2>&1 | grep -vE "^\[INFO\]"
else
    echo
    echo " 2/5  preprocessing skipped (reusing $CFG/OccupancyGrid3D.csv)"
fi

echo
echo "=============================================================="
echo " 3/5  filament simulation, two sources, ${SIM_TIME}s each"
echo "=============================================================="
bash "$BASE/scripts/_gaden_pipeline.sh" simulate "$SIM_TIME"

echo
echo "=============================================================="
echo " 4/5  playback scene (loop over the mature part of the run)"
echo "=============================================================="
python3 "$BASE/scripts/set_scene_loop.py" "$BASE/gaden_projects/plant_100m" 0.75 | head -8

echo
echo "=============================================================="
echo " 5/5  player + field export + plots"
echo "=============================================================="
bash "$BASE/scripts/_accept_gas.sh" 2>&1 | grep -vE "marker topics|Gas_Distribution|^$"

echo
echo "=============================================================="
echo " DONE   images: $BASE/plume_export/"
echo "=============================================================="
ls -1 "$BASE/plume_export"/*.png 2>/dev/null
