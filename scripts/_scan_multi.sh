#!/bin/bash
# Start gaden_player once and scan several (z, step) combinations.
# Usage: _scan_multi.sh            -> uses the default set below
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"

CFG=$HOME/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1
LOG=/tmp/gaden_player.log
rm -f "$LOG"

ros2 run gaden_player player --ros-args \
    -p projectPath:="$CFG" -p playbackID:=scene1 -p player_freq:=2.0 \
    > "$LOG" 2>&1 &
PID=$!
trap 'kill $PID 2>/dev/null' EXIT

for i in $(seq 1 60); do
    ros2 service list 2>/dev/null | grep -q odor_value && break
    sleep 0.5
done
echo "services ready"; sleep 1

for pair in "$@"; do
    STEP=${pair%%:*}
    Z=${pair##*:}
    echo
    echo "################ z=${Z} m   step=${STEP} m ################"
    python3 "$HOME/uav_dog_plume/scripts/scan_gaden.py" "$STEP" "$Z"
done

echo
echo "############ player problems ############"
grep -cE "does not exist" "$LOG" | sed 's/^/missing-file errors: /'
grep -E "ERROR" "$LOG" | grep -v "outside the environment" | head -10

kill $PID 2>/dev/null
sleep 0.5
echo done
