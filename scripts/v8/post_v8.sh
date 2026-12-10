#!/bin/bash
# Phase 4: reconstruct, convert to ASCII and export C / U / Vc for the
# GADEN wind CSV writer (scripts/cellcentres_to_gaden_csv.py parses ASCII lists).
set +u
source /opt/openfoam12/etc/bashrc
cd ~/uav_dog_plume/cfd/site_100m_v8 || exit 1

echo "########## 1. reconstructPar ##########"
reconstructPar -latestTime > log.reconstructPar 2>&1
echo "exit=$?"
T=$(ls -d [0-9]* 2>/dev/null | sort -g | tail -1)
echo "latest time = $T"

echo "########## 2. switch to ASCII + convert ##########"
sed -i 's/^writeFormat .*/writeFormat     ascii;/' system/controlDict
grep '^writeFormat' system/controlDict
foamFormatConvert -time "$T" > log.fmtconv 2>&1
echo "exit=$?"
tail -3 log.fmtconv

echo "########## 3. writeCellCentres / writeCellVolumes ##########"
postProcess -func writeCellCentres -time "$T" > log.writeCC 2>&1
echo "exit=$?"
postProcess -func writeCellVolumes -time "$T" > log.writeCV 2>&1
echo "exit=$?"
head -c 220 "$T/C" ; echo
head -c 220 "$T/V" 2>/dev/null || head -c 220 "$T/Vc"

echo "########## 4. wind CSV at 1 m (the GADEN sampling grid) ##########"
cd ~/uav_dog_plume || exit 1
python3 scripts/cellcentres_to_gaden_csv.py \
    --case cfd/site_100m_v8 --time "$T" --dx 1 --zmax 30 \
    --xmax 100 --ymax 100 --out cfd/wind_v8_at_cell_centers.csv
echo "exit=$?"
ls -la cfd/wind_v8_at_cell_centers.csv
