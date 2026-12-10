#!/bin/bash
set -u
cd ~/uav_dog_plume || exit 1

echo "=== 1) SDF validate ==="
gz sdf -k worlds/chemical_plant_v5.world 2>&1 | head -20

echo "=== 2) start server headless ==="
gz sim -s -r worlds/chemical_plant_v5.world > /tmp/gz_run.log 2>&1 &
GZPID=$!
sleep 10

echo "=== 3) model list ==="
gz model --list 2>&1 | head -25

echo "=== 4) warnings / errors ==="
grep -iE "error|fail|unable" /tmp/gz_run.log | head -15
echo "--- log tail ---"
tail -8 /tmp/gz_run.log

kill $GZPID 2>/dev/null
wait $GZPID 2>/dev/null
echo "=== done ==="
