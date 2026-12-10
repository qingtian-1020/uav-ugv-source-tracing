#!/bin/bash
# Phase 3 for the v8 world: steady RANS wind field (6 MPI ranks)
set +u
source /opt/openfoam12/etc/bashrc
cd ~/uav_dog_plume/cfd/site_100m_v8 || exit 1

echo "########## 1. decomposePar ##########"
rm -rf processor* 2>/dev/null
decomposePar -force > log.decomposePar 2>&1
echo "exit=$?"
tail -3 log.decomposePar

echo "########## 2. foamRun -parallel (6 procs) ##########"
/usr/bin/time -f "RSS=%MkB WALL=%es" mpirun -np 6 --use-hwthread-cpus --oversubscribe \
    foamRun -parallel -solver incompressibleFluid \
    > log.foamRun 2> log.foamRun.time
echo "exit=$?"
cat log.foamRun.time

echo "########## 3. reconstructPar ##########"
reconstructPar -latestTime > log.reconstructPar 2>&1
echo "exit=$?"

echo "########## 4. convergence ##########"
grep -E "^Time = " log.foamRun | tail -2
grep -E "Solving for Ux|Solving for Uy|Solving for p" log.foamRun | tail -9
tail -6 log.foamRun
