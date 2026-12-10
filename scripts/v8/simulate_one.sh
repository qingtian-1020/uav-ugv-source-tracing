#!/bin/bash
# One filament simulation, so each run fits in a single tool call.
#   simulate_one.sh sim_s1_h2s 300
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m_v8/environment_configurations/config1
source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

SIM=${1:-sim_s1_h2s}
SIM_TIME=${2:-300}
SIM_TIME=$(awk -v t="$SIM_TIME" 'BEGIN{printf "%.1f", t}')

rm -rf "$CFG/simulations/$SIM/result"
/usr/bin/time -f "RSS=%MkB WALL=%es" \
    ros2 run gaden_filament_simulator filament_simulator --ros-args \
        -p projectPath:="$CFG" -p simulationID:="$SIM" \
        -p sim_time:="$SIM_TIME" -p limitRate:=false 2>&1 \
    | grep -Ev "^\[INFO\].*(Iteration|Saving)" | tail -25
echo "snapshots: $(ls "$CFG/simulations/$SIM/result" 2>/dev/null | wc -l)"
du -sh "$CFG/simulations/$SIM/result" 2>&1
