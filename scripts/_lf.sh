#!/bin/bash
# Normalise line endings of every script to LF (some were authored on the Windows side).
set +u
cd "$HOME/uav_dog_plume" || exit 1
n=0
for f in scripts/*.sh scripts/*.py; do
    [ -f "$f" ] || continue
    if grep -q $'\r' "$f" 2>/dev/null; then
        sed -i 's/\r$//' "$f"
        echo "fixed CRLF: $f"
        n=$((n+1))
    fi
done
echo "total fixed: $n"
echo "=== drop stale partial install ==="
rm -rf "$HOME/uav_dog_plume/gaden_ws/install/simulated_anemometer"
rm -rf "$HOME/uav_dog_plume/gaden_ws/build/simulated_anemometer"
rm -rf "$HOME/uav_dog_plume/gaden_ws/build/simulated_gas_sensor"
rm -rf "$HOME/uav_dog_plume/gaden_ws/build/simulated_tdlas"
echo done
