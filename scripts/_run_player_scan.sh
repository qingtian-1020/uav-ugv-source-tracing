#!/bin/bash
# Start gaden_player, probe a few named points, then run a coarse grid scan.
# Usage: _run_player_scan.sh [step_m] [z_m]
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"

STEP=${1:-10}
Z=${2:-1.5}
CFG=$HOME/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1
LOG=/tmp/gaden_player.log
rm -f "$LOG"

ros2 run gaden_player player --ros-args \
    -p projectPath:="$CFG" \
    -p playbackID:=scene1 \
    -p player_freq:=2.0 \
    > "$LOG" 2>&1 &
PID=$!
echo "player pid=$PID"
trap 'kill $PID 2>/dev/null' EXIT

for i in $(seq 1 60); do
    ros2 service list 2>/dev/null | grep -q odor_value && break
    sleep 0.5
done
echo "services ready"
sleep 1

echo
echo "############ named probe ############"
python3 "$HOME/uav_dog_plume/scripts/probe_gaden.py"

echo
echo "############ grid scan ############"
python3 "$HOME/uav_dog_plume/scripts/scan_gaden.py" "$STEP" "$Z"

echo
echo "############ player log: problems only ############"
grep -E "ERROR|WARN|does not exist|outside" "$LOG" | sort | uniq -c | head -20
echo "(empty above == clean)"

kill $PID 2>/dev/null
sleep 0.5
echo done
