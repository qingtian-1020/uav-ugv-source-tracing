#!/bin/bash
set +u
source /opt/ros/jazzy/setup.bash
W=~/uav_dog_plume/gaden_ws
mkdir -p $W/src
cd $W/src || exit 1

# link the upstream packages into the workspace
for p in gaden_common gaden_msgs gaden_environment gaden_filament_simulator \
         gaden_player gaden_preprocessing simulated_gas_sensor simulated_anemometer simulated_tdlas; do
  [ -e "$p" ] || ln -s ~/uav_dog_plume/third_party/gaden/$p "$p"
done
ls -l | awk '{print $9, $10, $11}'

echo "=== colcon? ==="
COLCON=$HOME/.venv-colcon/bin/colcon
command -v colcon >/dev/null && COLCON=colcon
echo "using $COLCON"

cd $W || exit 1
$COLCON build --symlink-install --event-handlers console_cohesion+ \
  --packages-select gaden_common gaden_msgs gaden_environment gaden_filament_simulator \
                    gaden_player gaden_preprocessing simulated_gas_sensor simulated_anemometer \
  2>&1 | tail -70
echo "BUILD_EXIT=${PIPESTATUS[0]}"
