#!/bin/bash
# Run the steady solver for a bounded number of iterations so the run survives
# the per-call time limit: startFrom latestTime restarts from the newest written
# time in processor0/.  Note: no file in the case root may contain two dots -
# OpenFOAM's filePath() check aborts on names like log.foamRun.slice.time.
set +u
source /opt/openfoam12/etc/bashrc
cd ~/uav_dog_plume/cfd/site_100m_v8 || exit 1

NITER=${1:-600}
START=$(ls -d processor0/[0-9]* 2>/dev/null | sed "s|.*/||" | sort -g | tail -1)
START=${START:-0}
END2=$(( START + NITER ))

sed -i 's/^startFrom .*/startFrom       latestTime;/' system/controlDict
sed -i "s/^endTime .*/endTime         $END2;/" system/controlDict
echo "restart at t=$START  -> endTime=$END2  ($NITER iterations)"
grep -E '^startFrom|^endTime' system/controlDict

rm -f log.walltime
/usr/bin/time -f "RSS=%MkB WALL=%es" mpirun -np 6 --use-hwthread-cpus --oversubscribe \
    foamRun -parallel -solver incompressibleFluid \
    >> log.foamRun 2> log.walltime
echo "exit=$?"
cat log.walltime
grep -E '^Time = ' log.foamRun | tail -1
