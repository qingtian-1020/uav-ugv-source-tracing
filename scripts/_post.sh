#!/bin/bash
# Phase 3 step 10/11: flow balance check + cell centre / volume export
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1

echo "=== time directories ==="
ls -d [0-9]* 2>/dev/null

echo
echo "=== flow balance on the four side patches ==="
for p in inletW inletS outletE outletN; do
    printf '%-8s ' "$p"
    foamPostProcess -func "flowRatePatch(name=$p)" -latestTime 2>/dev/null \
        | grep -E 'sum' | tail -1
done

echo
echo "=== writeCellCentres ==="
foamPostProcess -func writeCellCentres -latestTime > log.writeCC 2>&1
echo "exit=$?"
tail -3 log.writeCC

echo
echo "=== writeCellVolumes ==="
foamPostProcess -func writeCellVolumes -latestTime > log.writeCV 2>&1
echo "exit=$?"
tail -3 log.writeCV

echo
echo "=== check C / V present ==="
LT=$(foamListTimes -latestTime)
echo "latestTime=$LT"
ls -la "$LT/C" "$LT/V" 2>&1
ls -la "$LT/U" 2>&1
head -22 "$LT/C"
