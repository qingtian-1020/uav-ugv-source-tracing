#!/bin/bash
cd ~/uav_dog_plume/gaden_projects/plant_100m_v8/environment_configurations/config1/simulations || exit 1
ls sim_s1_h2s/result | sed 's/iteration_//' | sort -n | tr '\n' ' ' | fold -w 160
echo
echo -n "count: "; ls sim_s1_h2s/result | wc -l
