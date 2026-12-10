#!/usr/bin/env bash
set +u
source /opt/openfoam12/etc/bashrc
cd /home/cdb/uav_dog_plume/cfd/site_100m_v8 || exit 1
rm -f log.checkMesh2
checkMesh -allGeometry -allTopology -setFormat vtk > log.checkMesh2 2>&1
echo "exit=$?"
grep -E "skew|concave|Failed|Mesh OK|Max skewness|Min volume|non-orth" log.checkMesh2 | head -12
echo "--- 问题点集合 ---"
ls -1 postProcessing/checkMesh/*/ 2>/dev/null
find . -maxdepth 3 -name '*bad*' -o -maxdepth 3 -name '*problem*' 2>/dev/null | head
