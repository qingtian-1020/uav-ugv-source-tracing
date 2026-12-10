#!/bin/bash
# Start gaden_player against the generated project, then probe its services.
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_dog_plume/gaden_ws/install/setup.bash"

CFG=$HOME/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1
LOG=/tmp/gaden_player.log
rm -f "$LOG"

ros2 run gaden_player player --ros-args \
    -p projectPath:="$CFG" \
    -p playbackID:=scene1 \
    -p player_freq:=2.0 \
    > "$LOG" 2>&1 &
PID=$!
echo "player pid=$PID  log=$LOG"

trap 'kill $PID 2>/dev/null' EXIT

for i in $(seq 1 40); do
    if ros2 service list 2>/dev/null | grep -q odor_value; then
        echo "services up after ${i} ticks"
        break
    fi
    sleep 0.5
done

echo "=== service list ==="
ros2 service list 2>/dev/null | grep -i -E "odor|wind"

echo
echo "=== probe ==="
python3 "$HOME/uav_dog_plume/scripts/probe_gaden.py"
echo "probe exit=$?"

echo
echo "=== player log (filtered) ==="
grep -E "ERROR|WARN|error|Found|wind|gas_types|Gas types|iteration" "$LOG" | head -40
echo "--- tail ---"
tail -12 "$LOG"

kill $PID 2>/dev/null
sleep 0.5
echo done
