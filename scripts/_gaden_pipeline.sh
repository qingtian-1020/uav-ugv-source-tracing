#!/bin/bash
# ---------------------------------------------------------------------------
# GADEN pipeline: preprocess the environment, then simulate each gas source.
#
#   stage 1  gaden_preprocessing        STL + wind CSV -> OccupancyGrid3D.csv
#                                       + wind/wind_iteration_0
#   stage 2  gaden_filament_simulator   one run per simulation in scene1.yaml
#   stage 3  gaden_player               (started separately, serves /odor_value)
#
# Usage:
#   _gaden_pipeline.sh preprocess
#   _gaden_pipeline.sh simulate 600
#   _gaden_pipeline.sh all 300
# ---------------------------------------------------------------------------
set +u

source /opt/ros/jazzy/setup.bash
WS=$HOME/uav_dog_plume/gaden_ws
CFG=$HOME/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "ERROR: $WS/install/setup.bash missing - the colcon build has not finished"
    exit 1
fi
source "$WS/install/setup.bash"

STAGE=${1:-all}
SIM_TIME=${2:-300}
# gaden_filament_simulator declares sim_time as a double, so "60" is rejected
# with InvalidParameterTypeException - always send a decimal literal.
SIM_TIME=$(awk -v t="$SIM_TIME" 'BEGIN{printf "%.1f", t}')

preprocess() {
    echo "########## stage 1: preprocessing ##########"
    echo "config : $CFG"
    if [ -f "$CFG/OccupancyGrid3D.csv" ]; then
        echo "OccupancyGrid3D.csv already exists - deleting so it is rebuilt"
        rm -f "$CFG/OccupancyGrid3D.csv"
        rm -rf "$CFG/wind"
    fi
    ros2 run gaden_preprocessing preprocessing --ros-args \
        -p projectPath:="$CFG"
    rc=$?
    echo "preprocessing exit=$rc"
    ls -la "$CFG/OccupancyGrid3D.csv" 2>&1
    ls -la "$CFG/wind" 2>&1
    return $rc
}

simulate() {
    echo "########## stage 2: filament simulation (${SIM_TIME}s each) ##########"
    for sim in sim_pocl3 sim_toluene; do
        echo
        echo "=== $sim ==="
        rm -rf "$CFG/simulations/$sim/result"
        /usr/bin/time -f "RSS=%MkB WALL=%es" \
            ros2 run gaden_filament_simulator filament_simulator --ros-args \
                -p projectPath:="$CFG" \
                -p simulationID:="$sim" \
                -p sim_time:="$SIM_TIME" \
                -p limitRate:=false 2>&1 \
            | grep -Ev "^\[INFO\]" | tail -25
        echo "$sim exit above"
        du -sh "$CFG/simulations/$sim/result" 2>&1
        echo "snapshots: $(ls "$CFG/simulations/$sim/result" 2>/dev/null | wc -l)"
    done
}

case "$STAGE" in
    preprocess) preprocess ;;
    simulate)   simulate ;;
    all)        preprocess && simulate ;;
    *)          echo "unknown stage '$STAGE' (use preprocess|simulate|all)"; exit 2 ;;
esac
