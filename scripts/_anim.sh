#!/bin/bash
# Start the player, dump a long snapshot sequence, then build the GIFs.
set +u
BASE=$HOME/uav_dog_plume
CFG=$BASE/gaden_projects/plant_100m/environment_configurations/config1
OUT=$BASE/plume_anim_export
LOG=/tmp/gaden_player_anim.log
N=${1:-32}
rm -f "$LOG"
mkdir -p "$OUT"
rm -f "$OUT"/*.npz "$OUT"/*.csv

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
echo "player up after ${i} ticks"
sleep 2

python3 "$BASE/scripts/export_plume.py" --samples "$N" --interval 0.6 --out "$OUT" \
    2>&1 | grep -E "^  \[|grid |snapshot [0-9]+ took|^wrote" | tail -8

kill $PID 2>/dev/null
sleep 0.5

echo "=== gif ==="
python3 "$BASE/scripts/animate_plume.py" --dir "$OUT" --fps 6
cp -f "$OUT"/*_anim.gif "$BASE/plume_export/" 2>/dev/null

echo "=== files ==="
ls -lh "$BASE"/plume_export/*.gif
