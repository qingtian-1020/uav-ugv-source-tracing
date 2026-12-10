#!/bin/bash
# Sanity-check the artefacts produced by gaden_preprocessing.
set +u
CFG=$HOME/uav_dog_plume/gaden_projects/plant_100m/environment_configurations/config1
OCC=$CFG/OccupancyGrid3D.csv
WIND=$CFG/wind/wind_iteration_0

echo "=== OccupancyGrid3D.csv ==="
ls -l "$OCC"
head -c 200 "$OCC"; echo
echo "--- first line token count ---"
head -1 "$OCC" | awk -F, '{print NF}'
echo "--- value histogram ---"
tr ',' '\n' < "$OCC" | sort | uniq -c | head -20

echo
echo "=== wind_iteration_0 ==="
ls -l "$WIND"
head -c 200 "$WIND"; echo
echo "--- lines ---"
wc -l < "$WIND"

echo
echo "=== config.yaml rewritten by preprocessing ==="
cat "$CFG/config.yaml"
