#!/bin/bash
# Phase 3 step 11: turn the converged CFD field into the GADEN wind CSV.
#   OpenFOAM-12's foamFormatConvert has NO -ascii/-fields flags: it rewrites
#   every field in the time directory using controlDict's writeFormat, so the
#   case dict is switched to ASCII for the duration of the export and restored.
set +u
source /opt/openfoam12/etc/bashrc
cd "$HOME/uav_dog_plume/cfd/site_100m" || exit 1
LT=2000

echo "=== 1. switch controlDict to ascii ==="
cp system/controlDict system/controlDict.bak
foamDictionary -entry writeFormat -set ascii system/controlDict > /dev/null
grep writeFormat system/controlDict

echo
echo "=== 2. foamFormatConvert -time $LT ==="
foamFormatConvert -time $LT > log.fmtconv 2>&1
echo "exit=$?"
tail -6 log.fmtconv

echo
echo "=== 3. restore controlDict ==="
mv system/controlDict.bak system/controlDict
grep writeFormat system/controlDict

echo
echo "=== 4. field formats at $LT ==="
for f in C U Vc p k epsilon nut; do
    if [ -f "$LT/$f" ]; then
        printf '%-8s ' "$f"
        sed -n '/^FoamFile/,/^}/p' "$LT/$f" | grep format
    fi
done

echo
echo "=== 5. run CSV binning ==="
python3 "$HOME/uav_dog_plume/scripts/cellcentres_to_gaden_csv.py" \
    --case "$HOME/uav_dog_plume/cfd/site_100m" \
    --time $LT --dx 1 --zmax 30 \
    --out "$HOME/uav_dog_plume/cfd/wind_at_cell_centers.csv"
echo "csv exit=$?"

echo
echo "=== 6. head of CSV ==="
head -4 "$HOME/uav_dog_plume/cfd/wind_at_cell_centers.csv" 2>&1
