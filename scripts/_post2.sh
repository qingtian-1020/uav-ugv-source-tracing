#!/bin/bash
# Phase 3 step 10: flow balance on the 4 side patches
# Phase 3 step 11: export cell centres + volumes in ASCII for CSV binning
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1

LT=2000

echo "=== 1. flow balance (patchFlowRate) ==="
: > log.flowbalance
for p in inletW inletS outletE outletN ground top; do
    echo "--- $p ---" >> log.flowbalance
    foamPostProcess -func "patchFlowRate(name=$p)" -time $LT >> log.flowbalance 2>&1
done
grep -E '^---|sum' log.flowbalance

echo
echo "=== 2. ASCII export of C and V ==="
cp system/controlDict system/controlDict.bak
foamDictionary -entry writeFormat -set ascii system/controlDict > /dev/null
foamDictionary -entry writeCompression -set off system/controlDict > /dev/null
grep -E 'writeFormat' system/controlDict

foamPostProcess -func writeCellCentres -time $LT > log.writeCC 2>&1
echo "writeCellCentres exit=$?"
foamPostProcess -func writeCellVolumes -time $LT > log.writeCV 2>&1
echo "writeCellVolumes exit=$?"

mv system/controlDict.bak system/controlDict
grep -E 'writeFormat' system/controlDict

echo
echo "=== 3. files ==="
ls -la $LT/C $LT/V $LT/U 2>&1
echo "--- head of C ---"
head -20 $LT/C
echo "--- head of V ---"
head -20 $LT/V
