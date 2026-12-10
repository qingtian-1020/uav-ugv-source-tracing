#!/bin/bash
# GADEN stage for chemical_plant_v4 (one NH3 source, south-east wind).
#   run_gaden_v4.sh preprocess
#   run_gaden_v4.sh simulate [seconds]
set +u
BASE=$HOME/uav_dog_plume
PROJ=$BASE/gaden_projects/plant_v4
CFG=$PROJ/environment_configurations/config1
SIMS="sim_v4_nh3"

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

STAGE=${1:-preprocess}
# 请求 720 s → 353 帧（iteration_0..352，t 0..704 s @2 s）= 12 min 播放。
# 实测末帧总比请求少 16 s（720→704、704→688），所以 12 min 就传 720。
SIM_TIME=${2:-720}
SIM_TIME=$(awk -v t="$SIM_TIME" 'BEGIN{printf "%.1f", t}')

preprocess() {
    echo "########## project tree ##########"
    rm -f "$CFG/OccupancyGrid3D.csv"
    rm -rf "$CFG/wind"
    python3 "$BASE/scripts/v4/make_gaden_project_v4.py" | tail -8
    echo "########## preprocessing ##########"
    ros2 run gaden_preprocessing preprocessing --ros-args -p projectPath:="$CFG"
    echo "preprocessing exit=$?"
    ls -la "$CFG/OccupancyGrid3D.csv" "$CFG/wind" 2>&1 | tail -5
    echo
    python3 "$BASE/scripts/v4/check_src_v4.py" "$CFG"
}

simulate() {
    for sim in $SIMS; do
        echo "########## $sim : ${SIM_TIME}s ##########"
        rm -rf "$CFG/simulations/$sim/result"
        /usr/bin/time -f "RSS=%MkB WALL=%es" \
            ros2 run gaden_filament_simulator filament_simulator --ros-args \
                -p projectPath:="$CFG" -p simulationID:="$sim" \
                -p sim_time:="$SIM_TIME" -p limitRate:=false 2>&1 \
            | grep -Ev "^\[INFO\]" | tail -10
        echo "snapshots: $(ls "$CFG/simulations/$sim/result" 2>/dev/null | wc -l)"
        du -sh "$CFG/simulations/$sim/result" 2>&1
    done
    python3 "$BASE/scripts/v4/set_loop_v4.py" "$PROJ" 30
}

case "$STAGE" in
    preprocess) preprocess ;;
    simulate)   simulate ;;
    *) echo "usage: run_gaden_v4.sh preprocess|simulate [s]"; exit 2 ;;
esac
