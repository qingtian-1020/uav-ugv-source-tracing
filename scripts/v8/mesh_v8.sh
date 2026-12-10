#!/bin/bash
# Phase 2 for the v8 world: surface features -> blockMesh -> snappyHexMesh
set +u
source /opt/openfoam12/etc/bashrc
cd ~/uav_dog_plume/cfd/site_100m_v8 || exit 1

echo "########## 0. clean ##########"
rm -rf constant/polyMesh 2>/dev/null
rm -f constant/triSurface/*.eMesh 2>/dev/null
ls constant/triSurface/

echo "########## 1. surfaceFeatures ##########"
surfaceFeatures > log.surfaceFeatures 2>&1
echo "exit=$?"
grep -E "Feature lines|Read|Creating" log.surfaceFeatures | tail -10
ls -la constant/triSurface/*.eMesh 2>/dev/null | awk '{print $5, $9}'

echo "########## 2. blockMesh ##########"
blockMesh > log.blockMesh 2>&1
echo "exit=$?"
grep -E "nCells|Mesh Information|cells:" log.blockMesh | tail -5

echo "########## 3. snappyHexMesh ##########"
/usr/bin/time -f "RSS=%MkB WALL=%es" snappyHexMesh -overwrite > log.snappyHexMesh 2> log.snappy.time
echo "exit=$?"
grep -E "^Cells:|Refined|Finished meshing|Failed|Layer addition" log.snappyHexMesh | tail -15
cat log.snappy.time

echo "########## 4. checkMesh ##########"
checkMesh -allTopology -allGeometry > log.checkMesh 2>&1
echo "exit=$?"
grep -E "cells:|regions:|Max skewness|Concave|non-orthogonality|Min volume|Failed|Mesh OK" log.checkMesh
