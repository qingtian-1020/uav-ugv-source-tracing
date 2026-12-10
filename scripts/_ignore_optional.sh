#!/bin/bash
# Put the three optional GADEN sensor-wrapper packages on the colcon ignore list.
#   simulated_gas_sensor / simulated_anemometer / simulated_tdlas depend on
#   olfaction_msgs (an external repo that cannot be cloned from this network).
#   Our robots read gas through plume_bringup/plume_sensor.py, which talks to
#   gaden_player's ROS services directly, so these wrappers are not needed.
set +u
WS=$HOME/uav_dog_plume/gaden_ws
for p in simulated_anemometer simulated_gas_sensor simulated_tdlas; do
    touch "$WS/src/$p/COLCON_IGNORE"
    echo "ignored: $p"
done
echo "=== install tree ==="
ls -1 "$WS/install"
