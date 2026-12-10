Chemical plant OpenFOAM 12 snappyHexMesh starter configuration
===============================================================

Extract the ZIP contents into the root of:
~/uav_dog_plume/cfd/chemical_plant

Then run:
  cd ~/uav_dog_plume/cfd/chemical_plant
  source /opt/openfoam12/etc/bashrc
  cp -a constant/polyMesh constant/polyMesh.beforeSnappy
  mkdir -p constant/triSurface
  for f in outer_wall main_road_walls building_A building_B reactor_tower storage_tank_1 storage_tank_2 storage_tank_3 pipe_rack uav_obstacle_course hazard_area ruins; do cp "geometry_stl/$f.stl" constant/triSurface/; done
  cp snappyHexMeshDict system/snappyHexMeshDict
  cp surfaceFeatureExtractDict system/surfaceFeatureExtractDict
  for f in constant/triSurface/*.stl; do surfaceCheck "$f"; done
  snappyHexMesh -overwrite 2>&1 | tee log.snappyHexMesh
  checkMesh -allTopology -allGeometry 2>&1 | tee log.checkMesh

IMPORTANT:
- This is a first-pass configuration; it has not been executed against your local case.
- Uses 12 model-level STL files only. Do not also add *__collision.stl or chemical_plant_overview.stl.
- locationInMesh is (0 0 25), intended to be a fluid point above obstacles; verify before running.
- addLayers is enabled. Boundary-layer extrusion may fail around thin 0.1 m slab and narrow rods. Inspect log; do not assume layers succeeded merely because snappy exits.
- Refinement level 3 means nominal cell size around 0.125 m from a 1 m base mesh and can increase cell count significantly. maxGlobalCells is 8 million.
- Run snappyHexMesh only after backing up the case. If it fails, share the final ~100 lines of log.snappyHexMesh.
- This does not configure U/p boundary conditions or fvSchemes/fvSolution for a solver; do not run simpleFoam yet.
