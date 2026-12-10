#!/usr/bin/env bash
exec >/tmp/stlbb.log 2>&1
/usr/bin/python3 /home/cdb/uav_dog_plume/scripts/_stlbb.py
echo "exit=$?"
ls -l /home/cdb/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1
