#!/bin/bash
# v4 wind-field stage driver.
#   run_v4_stage.sh mesh     surfaceFeatures -> blockMesh -> snappyHexMesh -> checkMesh
#   run_v4_stage.sh solve    decomposePar -> foamRun -parallel (6) -> reconstructPar
#   run_v4_stage.sh post     ASCII + writeCellCentres -> 1 m wind CSV for GADEN
set +u
source /opt/openfoam12/etc/bashrc
CASE=$HOME/uav_dog_plume/cfd/site_v4
STAGE=${1:?usage: run_v4_stage.sh mesh|solve|post}
cd "$CASE" || exit 1

if [ "$STAGE" = "mesh" ]; then
    echo "########## 0. clean ##########"
    # NOTE: never glob [0-9]* here.  It matches the "0" time directory and
    # wipes every field file, after which blockMesh runs fine but
    # snappyHexMesh / foamRun fail with "cannot find file 0/U".
    rm -rf constant/polyMesh processor* postProcessing 2>/dev/null
    for d in [0-9]*; do [ "$d" = "0" ] || rm -rf "$d"; done
    rm -f constant/triSurface/*.eMesh 2>/dev/null
    ls constant/triSurface/

    echo "########## 1. surfaceFeatures ##########"
    surfaceFeatures > log.surfaceFeatures 2>&1
    echo "exit=$?"
    grep -E "Feature lines|Read|Creating" log.surfaceFeatures | tail -12

    echo "########## 2. blockMesh ##########"
    blockMesh > log.blockMesh 2>&1
    echo "exit=$?"
    grep -E "nCells|Mesh Information|cells:" log.blockMesh | tail -5

    echo "########## 3. snappyHexMesh ##########"
    /usr/bin/time -f "RSS=%MkB WALL=%es" snappyHexMesh -overwrite \
        > log.snappyHexMesh 2> log.snappy.time
    echo "exit=$?"
    grep -E "^Cells:|Refined|Finished meshing|Failed|Layer addition" log.snappyHexMesh | tail -15
    cat log.snappy.time

    echo "########## 4. checkMesh ##########"
    checkMesh -allTopology -allGeometry > log.checkMesh 2>&1
    echo "exit=$?"
    grep -E "cells:|Max skewness|Concave|non-orthogonality|Min volume|Failed|Mesh OK|bounding box" log.checkMesh
fi

if [ "$STAGE" = "solve" ]; then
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
fi

if [ "$STAGE" = "post" ]; then
    echo "########## 1. latest time ##########"
    T=$(ls -d [0-9]* 2>/dev/null | sort -g | tail -1)
    echo "latest time = $T"
    [ -z "$T" ] && exit 1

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
    ls -l "$T/C" "$T/Vc" 2>&1 | tail -3

    echo "########## 4. wind CSV on the GADEN grid (x -50..70, y -40..40, z 0..30) ##########"
    cd $HOME/uav_dog_plume || exit 1
    python3 scripts/v4/wind_to_gaden_csv.py \
        --case cfd/site_v4 --time "$T" --dx 1 --zmax 30 \
        --xmin -50 --xmax 70 --ymin -40 --ymax 40 \
        --out cfd/wind_v4_at_cell_centers.csv
    echo "exit=$?"
    ls -la cfd/wind_v4_at_cell_centers.csv
fi
