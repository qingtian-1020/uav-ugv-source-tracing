#!/bin/bash
B=~/uav_dog_plume
echo "=== cfd/site_100m_v8 (case) ==="
du -sh $B/cfd/site_100m_v8
ls -la $B/cfd/site_100m_v8 | awk '{print $5, $9}'
echo "--- system ---"; ls -la $B/cfd/site_100m_v8/system | awk '{print $5, $9}'
echo "--- 0 ---"; ls -la $B/cfd/site_100m_v8/0 | awk '{print $5, $9}'
echo "--- constant ---"; ls -la $B/cfd/site_100m_v8/constant | awk '{print $5, $9}'
echo "--- triSurface ---"; ls -la $B/cfd/site_100m_v8/constant/triSurface | awk '{print $5, $9}'
echo "--- polyMesh ---"; ls -la $B/cfd/site_100m_v8/constant/polyMesh | awk '{print $5, $9}'
echo "=== wind csv ==="; ls -la $B/cfd/wind_v8_at_cell_centers.csv
echo "=== gaden project ==="; du -sh $B/gaden_projects/plant_100m_v8
find $B/gaden_projects/plant_100m_v8 -maxdepth 4 -type f | sed "s|$B/||" | sort
echo "=== export ==="; ls -la $B/plume_export_v8 | awk '{print $5, $9}'
