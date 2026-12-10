#!/bin/bash
set +u
source /opt/ros/jazzy/setup.bash
source $HOME/uav_dog_plume/gaden_ws/install/setup.bash
timeout 25 ros2 launch $HOME/uav_dog_plume/gaden_projects/plant_100m_v8/launch/dispersion_v8.launch.py player_freq:=4.0 2>&1 | head -30
echo "---- exit=$? (124 = survived until timeout, i.e. launch worked) ----"
