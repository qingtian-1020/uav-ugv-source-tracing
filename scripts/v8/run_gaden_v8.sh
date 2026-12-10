#!/bin/bash
# ---------------------------------------------------------------------------
# GADEN stage for chemical_plant_v8: preprocess -> 3 filament runs -> scene.
#
#   run_gaden_v8.sh preprocess
#   run_gaden_v8.sh simulate 300
#   run_gaden_v8.sh all 300
# ---------------------------------------------------------------------------
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m_v8/environment_configurations/config1
WS=$BASE/gaden_ws

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

STAGE=${1:-all}
SIM_TIME=${2:-720}
SIM_TIME=$(awk -v t="$SIM_TIME" 'BEGIN{printf "%.1f", t}')
SIMS="sim_s1_h2s sim_s2_nh3 sim_s3_so2"

preprocess() {
    echo "########## stage 1: project tree + preprocessing ##########"
    python3 "$BASE/scripts/v8/make_gaden_geom.py"
    python3 "$BASE/scripts/v8/make_gaden_project_v8.py" | tail -12
    rm -f "$CFG/OccupancyGrid3D.csv"
    rm -rf "$CFG/wind"
    ros2 run gaden_preprocessing preprocessing --ros-args -p projectPath:="$CFG"
    echo "preprocessing exit=$?"
    ls -la "$CFG/OccupancyGrid3D.csv" "$CFG/wind" 2>&1 | tail -5
    echo
    python3 "$BASE/scripts/v8/check_sources.py" "$CFG"
}

simulate() {
    echo "########## stage 2: filament simulation, ${SIM_TIME}s per source ##########"
    for sim in $SIMS; do
        echo
        echo "=== $sim ==="
        rm -rf "$CFG/simulations/$sim/result"
        /usr/bin/time -f "RSS=%MkB WALL=%es" \
            ros2 run gaden_filament_simulator filament_simulator --ros-args \
                -p projectPath:="$CFG" \
                -p simulationID:="$sim" \
                -p sim_time:="$SIM_TIME" \
                -p limitRate:=false 2>&1 \
            | grep -Ev "^\[INFO\]" | tail -12
        echo "snapshots: $(ls "$CFG/simulations/$sim/result" 2>/dev/null | wc -l)"
        du -sh "$CFG/simulations/$sim/result" 2>&1
    done
    echo
    python3 "$BASE/scripts/v8/set_scene_loop_v8.py" "$BASE/gaden_projects/plant_100m_v8" 30
}

case "$STAGE" in
    preprocess) preprocess ;;
    simulate)   simulate ;;
    all)        preprocess && simulate ;;
    *) echo "unknown stage '$STAGE' (preprocess|simulate|all)"; exit 2 ;;
esac
