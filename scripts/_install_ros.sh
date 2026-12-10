#!/bin/bash
# Install the corrected ROS side of plume_bringup and rebuild.
set +u
BASE=$HOME/uav_dog_plume
SRC=$BASE/ros2_ws/src/plume_bringup
STAGE=/mnt/d/workbuddyhuancun/无人机与机器狗溯源/_work

cp "$STAGE/plume_sensor.py"   "$SRC/plume_bringup/plume_sensor.py"
cp "$STAGE/patrol.py"         "$SRC/plume_bringup/patrol.py"
cp "$STAGE/gz_bridge.yaml"    "$SRC/config/gz_bridge.yaml"
cp "$STAGE/plant_sim.launch.py" "$SRC/launch/plant_sim.launch.py"

# XML comments may not contain "--"; the b2 header comment had "b2_simple --".
sed -i 's|b2_simple -- placeholder|b2_simple: placeholder|' \
    "$BASE/models/b2_simple/model.sdf"

for f in "$SRC/plume_bringup/plume_sensor.py" "$SRC/plume_bringup/patrol.py" \
         "$SRC/launch/plant_sim.launch.py"; do
    sed -i 's/\r$//' "$f"
    python3 -m py_compile "$f" && echo "  py_compile OK  $(basename "$f")"
done

echo
echo "=== sdf well-formed? ==="
python3 - <<'PY'
import xml.dom.minidom as m
m.parse("/home/cdb/uav_dog_plume/models/b2_simple/model.sdf")
print("  model.sdf well-formed")
m.parse("/home/cdb/uav_dog_plume/worlds/chemical_plant_v5.world")
print("  chemical_plant_v5.world well-formed")
PY

echo
echo "=== rebuild ==="
source /opt/ros/jazzy/setup.bash
cd "$BASE/ros2_ws" || exit 1
$HOME/.venv-colcon/bin/colcon build --symlink-install --parallel-workers 4 2>&1 | tail -12
echo "BUILD_EXIT=${PIPESTATUS[0]}"
