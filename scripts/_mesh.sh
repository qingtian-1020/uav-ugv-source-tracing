#!/bin/bash
# Phase 2: build the site_100m mesh
set +u
source /opt/openfoam12/etc/bashrc
cd ~/uav_dog_plume/cfd/site_100m || exit 1

echo "########## 0. clean previous ##########"
rm -rf constant/polyMesh constant/triSurface/*.eMesh 0/uniform 2>/dev/null
ls constant/triSurface/

echo "########## 1. surfaceFeatures ##########"
surfaceFeatures > log.surfaceFeatures 2>&1
echo "exit=$?"
tail -5 log.surfaceFeatures
ls -la constant/triSurface/*.eMesh 2>/dev/null | awk '{print $5, $9}'

echo "########## 2. blockMesh ##########"
blockMesh > log.blockMesh 2>&1
echo "exit=$?"
tail -8 log.blockMesh

echo "########## 3. snappyHexMesh (this is the slow one) ##########"
/usr/bin/time -v snappyHexMesh -overwrite > log.snappyHexMesh 2> log.snappy.time
echo "exit=$?"
grep -E "Cells:|Refined|Finished meshing|Failed" log.snappyHexMesh | tail -12
grep -E "Maximum resident" log.snappy.time

echo "########## 4. checkMesh ##########"
checkMesh -allTopology -allGeometry > log.checkMesh 2>&1
echo "exit=$?"
grep -E "cells:|regions:|Max skewness|Concave|non-orthogonality|Min volume|Failed|Mesh OK" log.checkMesh
