#!/bin/bash
# Flow balance + ASCII export of C / Vc, and a quick patched-CSV sanity peek
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1
LT=2000

echo "=== 1. flow balance ==="
rm -f log.flowbalance
for p in inletW inletS outletE outletN ground top; do
    foamPostProcess -func "patchFlowRate(name=$p,patch=$p)" -time $LT \
        > tmp_$p.log 2>&1
    v=$(grep -E 'sum' tmp_$p.log | tail -1)
    printf '%-8s %s\n' "$p" "$v"
    cat tmp_$p.log >> log.flowbalance
    rm -f tmp_$p.log
done

echo
echo "=== 2. ASCII export: C and Vc ==="
cp system/controlDict system/controlDict.bak
foamDictionary -entry writeFormat -set ascii system/controlDict > /dev/null
foamPostProcess -func writeCellCentres -time $LT > log.writeCC 2>&1
echo "writeCellCentres exit=$?"
foamPostProcess -func writeCellVolumes -time $LT > log.writeCV 2>&1
echo "writeCellVolumes exit=$?"
mv system/controlDict.bak system/controlDict

echo
echo "=== 3. result files ==="
ls -la $LT/C $LT/Vc 2>&1
echo "--- C header (lines 18-24) ---"
sed -n '18,24p' $LT/C
echo "--- Vc header (lines 18-24) ---"
sed -n '18,24p' $LT/Vc
