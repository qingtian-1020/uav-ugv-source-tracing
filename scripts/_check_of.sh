#!/bin/bash
source /opt/openfoam12/etc/bashrc 2>/dev/null || true
echo "WM_PROJECT_VERSION=$WM_PROJECT_VERSION"
echo "=== which ==="
for c in foamRun foamPostProcess blockMesh snappyHexMesh checkMesh surfaceFeatures surfaceFeatureExtract decomposePar mpirun simpleFoam; do
  printf "%-24s %s\n" "$c" "$(command -v $c || echo MISSING)"
done
echo "=== surfaceFeatures tutorial dict name ==="
find /opt/openfoam12/tutorials -name "*surfaceFeature*Dict*" 2>/dev/null | head -5
echo "=== atmBoundaryLayer patches ==="
ls /opt/openfoam12/src/atmosphericModels/derivedFvPatchFields/ 2>/dev/null
echo "=== solvers dir ==="
ls /opt/openfoam12/src/finiteVolume/cfdTools/general/solver 2>/dev/null | head
echo "=== caseDicts/setConstraintTypes ==="
ls /opt/openfoam12/etc/caseDicts/setConstraintTypes 2>/dev/null || echo MISSING
