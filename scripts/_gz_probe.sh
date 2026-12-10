#!/bin/bash
# Boot the plant world headless, spawn the B2 placeholder, then dump the real
# gz topic list with types.  This is the only reliable way to write
# gz_bridge.yaml - the topic names and message types depend on which system
# plugins the SDF actually loads, and guessing them produces a bridge that
# silently forwards nothing.
set +u
BASE=$HOME/uav_dog_plume
LOG=/tmp/gz_server.log
rm -f "$LOG"

export GZ_SIM_RESOURCE_PATH=$BASE/models
gz sim -r -s -v 2 "$BASE/worlds/chemical_plant_v5.world" > "$LOG" 2>&1 &
GPID=$!
trap 'kill $GPID 2>/dev/null' EXIT

for i in $(seq 1 40); do
    gz topic -l >/dev/null 2>&1 && break
    sleep 0.5
done
echo "=== server up after $i ticks ==="
sleep 2

echo
echo "=== spawn b2_simple ==="
gz service -s /world/chemical_plant_v5/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 5000 \
   --req "sdf_filename: \"$BASE/models/b2_simple/model.sdf\", name: \"b2_simple\", pose: {position: {x: 5, y: 5, z: 0.05}}" \
   2>&1 | tail -3

sleep 4

echo
echo "=== gz topics ==="
gz topic -l 2>&1 | sort

echo
echo "=== message types ==="
for t in $(gz topic -l 2>/dev/null | grep -v "^/clock" | head -30); do
    ty=$(gz topic -i -t "$t" 2>/dev/null | grep -oP 'gz\.msgs\.\w+' | head -1)
    printf '  %-46s %s\n' "$t" "$ty"
done

echo
echo "=== world stats (proves the physics loaded) ==="
gz service -s /world/chemical_plant_v5/scene/info \
   --reqtype gz.msgs.Empty --reptype gz.msgs.Scene \
   --timeout 5000 2>&1 | head -30

echo
echo "=== server errors ==="
grep -iE "error|warn" "$LOG" | head -20

kill $GPID 2>/dev/null
sleep 1
echo done
