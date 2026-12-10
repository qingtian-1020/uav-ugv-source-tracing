#!/bin/bash
# Playback + 3-D field export for plant_100m_v8 (three sources).
#   accept_gas_v8.sh [samples]
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m_v8/environment_configurations/config1
LOG=/tmp/gaden_player_v8.log
N=${1:-4}
rm -f "$LOG"

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

ros2 run gaden_player player --ros-args \
    -p projectPath:="$CFG" -p playbackID:=scene1 -p player_freq:=2.0 \
    > "$LOG" 2>&1 &
PID=$!
trap 'kill $PID 2>/dev/null' EXIT

for i in $(seq 1 120); do
    ros2 service list 2>/dev/null | grep -q odor_value && break
    sleep 0.5
done
echo "odor_value up after ${i} ticks"; sleep 3

echo "--- gas types advertised by the player ---"
ros2 topic echo /source_visualization --once 2>/dev/null | head -20

echo
echo "--- export ${N} snapshots at 1 m ---"
python3 "$BASE/scripts/export_plume.py" \
    --cfg "$CFG" --out "$BASE/plume_export_v8" --samples "$N" --interval 3

echo
echo "--- player errors ---"
grep -E "ERROR" "$LOG" | grep -v "outside the environment" | head -5
echo "(nothing above == clean)"
kill $PID 2>/dev/null
sleep 0.5
echo done
