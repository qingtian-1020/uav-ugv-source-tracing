#!/bin/bash
# Final gas-dispersion acceptance run:
#   1. start gaden_playe
#   2. confirm the RViz marker topics the player publishes are live
#   3. export 6 snapshots of the full 3-D field to npz + summary.csv
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m/environment_configurations/config1
LOG=/tmp/gaden_player.log
rm -f "$LOG"

source /opt/ros/jazzy/setup.bash
source "$BASE/gaden_ws/install/setup.bash"

ros2 run gaden_player player --ros-args \
    -p projectPath:="$CFG" -p playbackID:=scene1 -p player_freq:=2.0 \
    > "$LOG" 2>&1 &
PID=$!
trap 'kill $PID 2>/dev/null' EXIT

for i in $(seq 1 60); do
    ros2 service list 2>/dev/null | grep -q odor_value && break
    sleep 0.5
done
echo "services ready after ${i} ticks"; sleep 2

echo
echo "=== everything the player advertises ==="
ros2 service list 2>/dev/null | grep -E "odor|wind"
ros2 topic list 2>/dev/null | grep -E "Gas_Distribution|source_visualization"

echo
echo "=== marker topics actually publishing? ==="
for t in /Gas_Distribution /source_visualization; do
    printf '%-24s ' "$t"
    timeout 8 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" || echo "(no data)"
done

echo
echo "=== export ==="
python3 "$BASE/scripts/export_plume.py" --samples 6 --interval 3 --every 40

echo
echo "=== player errors ==="
grep -E "ERROR" "$LOG" | grep -v "outside the environment" | head -5
echo "(nothing above == clean)"

kill $PID 2>/dev/null
sleep 0.5
echo done
