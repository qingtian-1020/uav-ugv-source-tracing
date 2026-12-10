#!/bin/bash
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1

echo "=== log.flowbalance (first 40 lines) ==="
head -40 log.flowbalance

echo
echo "=== log.writeCV ==="
cat log.writeCV

echo
echo "=== where did V go? search dirs ==="
find . -maxdepth 2 -name V -newermt '-20 minutes' 2>/dev/null

echo
echo "=== patchFlowRate usage ==="
grep -rn "patchFlowRate" /opt/openfoam12/etc/caseDicts/postProcessing/ 2>/dev/null
echo "--- file ---"
cat /opt/openfoam12/etc/caseDicts/postProcessing/flowRate/patchFlowRate 2>/dev/null
