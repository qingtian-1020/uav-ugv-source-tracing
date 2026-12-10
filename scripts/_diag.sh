#!/bin/bash
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1

echo "=== controlDict format settings ==="
grep -E 'writeFormat|writeCompression|writePrecision' system/controlDict

echo
echo "=== available postProcess functions matching cell/flow ==="
foamPostProcess -list 2>/dev/null | grep -iE 'cell|flowRate|vol' 

echo
echo "=== try flowRatePatch verbose ==="
foamPostProcess -func "flowRatePatch(name=outletE)" -latestTime 2>&1 | tail -20
