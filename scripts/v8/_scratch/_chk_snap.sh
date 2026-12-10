#!/bin/bash
cd ~/uav_dog_plume/gaden_projects/plant_100m_v8/environment_configurations/config1/simulations || exit 1
for s in sim_s1_h2s sim_s2_nh3 sim_s3_so2; do
    n=$(ls "$s/result" | wc -l)
    first=$(ls "$s/result" | head -1)
    last=$(ls "$s/result" | tail -1)
    echo "$s: files=$n first=$first last=$last"
done
