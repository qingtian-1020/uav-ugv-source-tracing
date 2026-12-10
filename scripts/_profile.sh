#!/bin/bash
# Start gaden_player and run a vertical profile above the tank farm.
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

echo
echo "=== vertical profile at the toluene source (80.5, 50.5) ==="
python3 "$HOME/uav_dog_plume/scripts/query_gaden.py" \
    80.5,50.5,10.5 80.5,50.5,12.5 80.5,50.5,13.5 80.5,50.5,15.5 \
    80.5,50.5,18.5 80.5,50.5,22.5 80.5,50.5,28.5

echo
echo "=== along the plume centreline, z = 12.5 / 14.5 ==="
python3 "$HOME/uav_dog_plume/scripts/query_gaden.py" \
    82.5,52.5,12.5 85.5,55.5,12.5 90.5,60.5,12.5 95.5,65.5,12.5 99.5,69.5,12.5 \
    82.5,52.5,14.5 85.5,55.5,14.5 90.5,60.5,14.5 95.5,65.5,14.5 99.5,69.5,14.5

echo
echo "=== around the workshop door, z = 1.5 ==="
python3 "$HOME/uav_dog_plume/scripts/query_gaden.py" \
    18.5,10.5,1.5 18.5,7.5,1.5 18.5,14.5,1.5 22.5,20.5,1.5 17.5,27.5,1.5 \
    20.5,30.5,1.5 24.5,33.5,1.5 29.5,35.5,1.5

echo
echo "=== problems ==="
grep -E "ERROR" "$LOG" | grep -v "outside the environment" | head
echo "(nothing above == clean)"
kill $PID 2>/dev/null
sleep 0.5
echo done
