#!/bin/bash
# ---------------------------------------------------------------------------
# run_all_v8.sh -- the whole chemical_plant_v8 chain, start to finish.
#
#   run_all_v8.sh mesh     parse world -> STL + dicts -> blockMesh -> snappy
#   run_all_v8.sh wind     steady RANS wind field (6 ranks, sliced by NITER)
#   run_all_v8.sh export   reconstruct -> ASCII -> 1 m wind CSV for GADEN
#   run_all_v8.sh gas      GADEN project -> preprocessing -> 3 x 180 s -> scene
#   run_all_v8.sh figures  player + 3-D export + RGB figures
#   run_all_v8.sh all      everything in order (wind uses 2 x 600 iterations)
#
# Every stage is idempotent: re-running rebuilds only that stage.
# ---------------------------------------------------------------------------
set +u
BASE=$HOME/uav_dog_plume
V8=$BASE/scripts/v8
STAGE=${1:-all}
NITER=${2:-600}

case "$STAGE" in
  mesh)
    python3 "$V8/parse_world.py" "$BASE/worlds/chemical_plant_v8.world" \
        "$BASE/worlds/v8_geometry.json" > "$BASE/worlds/v8_geometry.txt"
    python3 "$V8/gen_case_v8.py"
    bash "$V8/mesh_v8.sh"
    ;;
  wind)
    bash "$V8/solve_slice.sh" "$NITER"
    ;;
  export)
    bash "$V8/post_v8.sh"
    ;;
  gas)
    bash "$V8/run_gaden_v8.sh" preprocess
    bash "$V8/simulate_one.sh" sim_s1_h2s 180
    bash "$V8/simulate_one.sh" sim_s2_nh3 180
    bash "$V8/simulate_one.sh" sim_s3_so2 180
    python3 "$V8/set_scene_loop_v8.py" "$BASE/gaden_projects/plant_100m_v8" 0.6
    ;;
  figures)
    bash "$V8/accept_gas_v8.sh" 4
    python3 "$V8/plot_plume_v8.py" --dir plume_export_v8
    ;;
  all)
    bash "$0" mesh && bash "$0" wind 600 && bash "$0" wind 300 \
      && bash "$0" export && bash "$0" gas && bash "$0" figures
    ;;
  *)
    echo "usage: run_all_v8.sh [mesh|wind|export|gas|figures|all] [niter]"; exit 2;;
esac
