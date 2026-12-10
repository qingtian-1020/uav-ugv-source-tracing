#!/bin/bash
set +u
W=$HOME/uav_dog_plume/worlds/chemical_plant_v5.world

echo "=== models declared in chemical_plant_v5.world ==="
grep -n '<model name=' "$W"

echo
echo "=== plugins declared ==="
grep -n 'filename=' "$W"

echo
echo "=== ros_gz installed? ==="
ls -d /opt/ros/jazzy/share/ros_gz_bridge /opt/ros/jazzy/share/ros_gz_sim 2>&1
ls /opt/ros/jazzy/lib/ros_gz_bridge 2>&1

echo
echo "=== gz sim systems available ==="
ls /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins/ 2>/dev/null | head -40

echo
echo "=== GADEN build progress ==="
ls "$HOME/uav_dog_plume/gaden_ws/build" 2>/dev/null
