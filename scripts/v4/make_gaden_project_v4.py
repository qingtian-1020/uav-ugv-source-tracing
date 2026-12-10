#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_gaden_project_v4.py  --  GADEN project for chemical_plant_v4.world

One continuous NH3 (light gas) release on the storage_tank_1 shell at 0.6 m,
SOUTH-EAST wind (meteorological 135 deg, flow towards the north-west).

Inputs (from the CFD stage, same STLs snappy snapped to)
    cfd/site_v4/constant/triSurface/*.stl
    cfd/wind_v4_at_cell_centers.csv

Output
    gaden_projects/plant_v4/
        gaden.gproj
        cad_models/           bounds.stl + 9 obstacle STLs (symlinks)
        wind_simulations/     wind_0.csv (symlink)
        environment_configurations/config1/
            config.yaml, OccupancyGrid3D.csv (after preprocessing)
            scenes/scene1.yaml
            simulations/sim_v4_h2s/sim.yaml

WHY THE ENVIRONMENT IS NOT [0,100]x[0,80]
    v4's origin sits at the centre of the site (x -50..50, y -40..40).  The
    GADEN grid must use the same frame as Gazebo, otherwise gaden_player and
    sensor_suite sample the wrong cell.  The box here is x -50..70 (20 m of
    open ground beyond the east gate), y -40..40, z 0..30  -> 120 x 80 x 30.

SOURCE SITING  (a design decision, not a free parameter)
    The first draft released at the FOOT OF A BUILDING WALL, (12.0, 6.5, 0.4),
    chosen backwards from "the dog's nose is at 0.35 m".  Three things are wrong
    with that, and each of them alone kills an STE demo:

      1. a wall foot has no pressurised part on it.  Real releases happen at
         flanges, nozzles, valve packings and seals, i.e. on EQUIPMENT, 0.2-2.5 m
         above grade.  A leak attached to nothing is a leak no incident report
         can describe;
      2. a wall foot is a STAGNATION zone.  Behind the 3 m perimeter wall and in
         the building corner the steady RANS velocity is ~0, so filaments pile up
         and GADEN reports a static blob of thousands of ppm.  That blob is a
         solver artefact - and it LOOKS like a source, so an STE algorithm gets
         dragged to the wall corner instead of to the equipment;
      3. a light gas (NH3, SG 0.59) released at 0.4 m rises out of the layer the
         dog can smell.  GADEN carries one specific-gravity term in its buoyancy,
         so it would paper over the mistake instead of showing it.

    The release is therefore on the SHELL OF storage_tank_1, 0.6 m above grade -
    a bottom-outlet / drain flange, the most common ammonia leak point on a tank
    farm, and low enough that the dog's nose (0.35 m) samples the same 1 m voxel
    layer as the release itself.  The tank (r = 2 m, h = 5 m, centre 22,-23) sits
    at the south edge of the site; under the SOUTH-EAST wind the plume leaving
    its northern flank is carried north-west across the 9 m main road and up the
    26 m corridor between building_A and building_B, i.e. INTO the plant, and
    only meets a wall after ~45 m.  The release sits on the northern flank, just
    outside the r = 2 m wake, so the streak starts in accelerated free stream
    instead of inside a recirculation bubble (the earlier, rejected, source was
    on the building_B wall foot at (12, 6.5), where the measured speed is
    1.01 m/s at 291 deg, i.e. a corner-eddy trap).

TWO TRAPS (both cost a silent zero-concentration run)
    1. filamentInitialSigma is CENTIMETRES; filamentGrowthGamma is d(sigma^2)/dt
       in cm^2/s.  Giving a 0.30 m radius and a 0.15 m/s growth rate therefore
       means sigma0 = 30 and gamma = 2*0.30*0.15 = 0.09 m^2/s = 900 cm^2/s.
    2. the source must sit in a FREE voxel.  GADEN marks every cell a triangle
       merely touches as solid, so a release drawn exactly ON the shell (tank
       surface at y = -21.0) lands in the solid cell y in [-21,-20] and returns
       exactly 0 ppm with no error.  A 1 m voxel cannot resolve a 2 m-radius
       curved shell any finer than "the first free cell", so the release is at
       y = -19.5.  That 1.5 m standoff is a VOXELISATION OFFSET, not a claim
       that gas appears 1.5 m out in mid air; refining just the tank area to
       0.25 m would cut it to ~0.4 m at 4x the cell count plus a wind re-export.
"""
import math
import os
import sys

BASE = os.path.expanduser("~/uav_dog_plume")
TRI = os.path.join(BASE, "cfd", "site_v4", "constant", "triSurface")
WIND_CSV = os.path.join(BASE, "cfd", "wind_v4_at_cell_centers.csv")
PROJ = os.path.join(BASE, "gaden_projects", "plant_v4")
CFG = os.path.join(PROJ, "environment_configurations", "config1")

ENV = (-50.0, 70.0, -40.0, 40.0, 0.0, 30.0)     # xmin,xmax,ymin,ymax,zmin,zmax
CELL = 1.0
EMPTY_POINT = (0.0, 4.0, 1.5)                    # open yard, west of the rack

MODELS = ["bldg_a", "bldg_b", "tower", "tanks", "rack",
          "course", "hazard", "ruins", "walls"]

SOURCE = dict(
    key="v4_nh3",
    label="v4 | storage_tank_1 drain flange, voxel-centred (k=0) | NH3 light gas | SE wind 135 deg | 4.0 m/s",
    # VOXEL ALIGNMENT: grid is 120x80x30 @1 m with min (-50,-40,0), so cell
    # centres are at x = -49.5, -48.5, ...  The drain flange sits at the tank
    # shell around x = 21.0; the first free cell off the shell is i = 72, whose
    # centre is -50 + 72.5 = 22.5.  z is the k = 0 layer centre, 0.5 m.
    # Do NOT type a face value like 22.0: GADEN truncates (p-min)/cell, so 22.0
    # lands on the boundary between cells 71 and 72 and one ULP decides which.
    pos=(22.5, -19.5, 0.5),
    gas=1,                 # GADEN enum: methane, SG 0.554 (NH3 is 0.587)
    gas_name="NH3 (methane proxy, SG 0.554 vs 0.587)",
    ppm=100,
    sigma0=0.30,           # m
    growth=0.15,           # m/s: d(sigma)/dt.  0.30 was tuned for the 4.5 m/s
                           # v8 wind; here the tank farm runs at 1.2 m/s, so
                           # 0.30 would give sigma = 6 m after 20 s and smear the
                           # streak into a blob.  Intensity sigma_v/u ~ 0.12.
    nfil=110,
    rgb=(0.15, 0.40, 1.00),
)
DT = 0.1
SIM_TIME = 180.0
SAVE_DT = 2.0

CONFIG_YAML = """\
# GADEN environment for chemical_plant_v4.world.
# Paths resolve relative to THIS file's directory (config1/).
models:
{models}
outlets_models:
  - ../../cad_models/bounds.stl

# The reader appends "_{{i}}.csv" -> wind_simulations/wind_0.csv
unprocessed_wind_files: ../../wind_simulations/wind

# A point guaranteed to sit in free air; the flood fill starts here to decide
# which cells are reachable (Free) and which are sealed inside solids.
empty_point: [{ex}, {ey}, {ez}]

# Must match the spacing of the wind CSV grid (dx = 1 m).
cell_size: {cell}

# false -> the CSV carries one position + one velocity per line (our CFD export)
uniformWind: false
"""

SIM_YAML = """\
# ---------------------------------------------------------------------------
# {label}
# ---------------------------------------------------------------------------
source:
  sourceType: point
  # Leak point, metres, GADEN frame (identical to the Gazebo world frame).
  position: [{px}, {py}, {pz}]
  # {gas_name}
  # The enum only sets the specific gravity used by the buoyancy term.
  gasType: {gas}

deltaTime: {dt}
windIterationDeltaTime: 1
temperature: 298
pressure: 1

# Filament emission.  numFilaments_sec scales the mass release rate.
filamentPPMcenter: {ppm}
# CENTIMETRES.  0.35 m requested -> 35 cm.
filamentInitialSigma: {sigma_cm}
# d(sigma^2)/dt in cm^2/s = 2*sigma0*(dsigma/dt) with sigma0 and ds/dt in metres.
filamentGrowthGamma: {gamma_cm}
# 0 = no cap.  v4 filaments leave the 120x80 m domain in ~30-50 s, so
# sigma stays around 2-3 m and the cap is not needed (and the shipped
# 704 s field was produced without it).
filamentMaxSigma: 0
filamentNoise_std: 0.02
numFilaments_sec: {nfil}

expectedNumIterations: {iters}
saveResults: true
saveDeltaTime: {save_dt}
preCalculateConcentrations: true

# One steady wind map only, so the loop is pinned to index 0.
windLooping:
  loop: true
  from: 0
  to: 0
"""


def write_bounds_stl(path):
    """Box walls (5 faces, no bottom), double sided, 1 mm inside the domain.

    Occupy() marks the cells on the side a triangle normal points AWAY from, so
    a single outward-wound shell only flags two faces and filaments pile up
    against an invisible wall.  The 1 mm inset keeps coordsToIndices(max) from
    returning an index outside the grid, which is silently dropped.
    """
    x0, x1, y0, y1, z0, z1 = ENV
    e = 1e-3
    x1, y1, z1 = x1 - e, y1 - e, z1 - e
    quads = [
        ((x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1), (-1, 0, 0)),
        ((x1, y0, z0), (x1, y0, z1), (x1, y1, z1), (x1, y1, z0), (1, 0, 0)),
        ((x0, y0, z0), (x0, y0, z1), (x1, y0, z1), (x1, y0, z0), (0, -1, 0)),
        ((x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1), (0, 1, 0)),
        ((x0, y0, z1), (x0, y1, z1), (x1, y1, z1), (x1, y0, z1), (0, 0, 1)),
    ]
    lines = ["solid gaden_bounds"]
    for p0, p1, p2, p3, n in quads:
        for tri in ((p0, p1, p2), (p0, p2, p3)):
            for nn, tv in ((n, tri), (tuple(-c for c in n), tri[::-1])):
                lines.append("  facet normal %.6f %.6f %.6f" % nn)
                lines.append("    outer loop")
                for v in tv:
                    lines.append("      vertex %.6f %.6f %.6f" % v)
                lines.append("    endloop")
                lines.append("  endfacet")
    lines.append("endsolid gaden_bounds")
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(quads) * 4


def main():
    for m in MODELS:
        if not os.path.exists(os.path.join(TRI, m + ".stl")):
            sys.exit("missing obstacle STL: %s" % os.path.join(TRI, m + ".stl"))
    if not os.path.exists(WIND_CSV):
        sys.exit("missing wind CSV: %s (run the CFD post stage first)" % WIND_CSV)

    for d in [os.path.join(PROJ, "cad_models"),
              os.path.join(PROJ, "wind_simulations"),
              os.path.join(CFG, "scenes"),
              os.path.join(CFG, "simulations", "sim_" + SOURCE["key"])]:
        os.makedirs(d, exist_ok=True)

    with open(os.path.join(PROJ, "gaden.gproj"), "w", newline="\n") as f:
        f.write("# Gaden Project\nversionMajor: 3\nversionMinor: 0\n"
                "configurationsDirectory: environment_configurations\n")

    ntri = write_bounds_stl(os.path.join(PROJ, "cad_models", "bounds.stl"))
    print("bounds.stl : %d triangles over x %.0f..%.0f  y %.0f..%.0f  z %.0f..%.0f"
          % ((ntri,) + ENV))

    for m in MODELS:
        dst = os.path.join(PROJ, "cad_models", m + ".stl")
        if os.path.islink(dst) or os.path.exists(dst):
            os.remove(dst)
        os.symlink(os.path.join(TRI, m + ".stl"), dst)
    print("models     : %d STLs linked" % len(MODELS))

    dst = os.path.join(PROJ, "wind_simulations", "wind_0.csv")
    if os.path.islink(dst) or os.path.exists(dst):
        os.remove(dst)
    os.symlink(WIND_CSV, dst)
    print("wind_0.csv -> %s (%.1f MB)"
          % (WIND_CSV, os.path.getsize(WIND_CSV) / 1e6))

    models_block = "\n".join("  - ../../cad_models/%s.stl" % m for m in MODELS)
    with open(os.path.join(CFG, "config.yaml"), "w", newline="\n") as f:
        f.write(CONFIG_YAML.format(models=models_block, ex=EMPTY_POINT[0],
                                   ey=EMPTY_POINT[1], ez=EMPTY_POINT[2],
                                   cell=CELL))

    with open(os.path.join(CFG, "scenes", "scene1.yaml"), "w", newline="\n") as f:
        f.write("# One source.  `to` is rewritten by set_loop_v4.py after the run.\n"
                "playback_initial_iteration: 0\n"
                "playback_loop:\n  loop: false\n  from: 0\n  to: 0\n"
                "simulations:\n"
                "  - sim: sim_%s\n    gas_color: [%.2f, %.2f, %.2f]\n"
                % ((SOURCE["key"],) + SOURCE["rgb"]))

    s = SOURCE
    sigma_cm = int(round(s["sigma0"] * 100.0))
    gamma_si = 2.0 * s["sigma0"] * s["growth"]
    gamma_cm = int(round(gamma_si * 1e4))
    txt = SIM_YAML.format(label=s["label"], px=s["pos"][0], py=s["pos"][1],
                          pz=s["pos"][2], gas=s["gas"], gas_name=s["gas_name"],
                          dt=DT, ppm=s["ppm"], sigma_cm=sigma_cm,
                          gamma_cm=gamma_cm, nfil=s["nfil"],
                          iters=int(round(SIM_TIME / DT)), save_dt=SAVE_DT)
    path = os.path.join(CFG, "simulations", "sim_" + s["key"], "sim.yaml")
    with open(path, "w", newline="\n") as f:
        f.write(txt)

    nx = int(round((ENV[1] - ENV[0]) / CELL))
    ny = int(round((ENV[3] - ENV[2]) / CELL))
    nz = int(round((ENV[5] - ENV[4]) / CELL))
    print("\nsource   : %s  (%.1f, %.1f, %.1f)  NH3  %d fil/s  %d ppm"
          % ("sim_" + s["key"], s["pos"][0], s["pos"][1], s["pos"][2],
             s["nfil"], s["ppm"]))
    print("sigma    : %.2f m -> %d cm ; gamma %.3f m^2/s -> %d cm^2/s"
          % (s["sigma0"], sigma_cm, gamma_si, gamma_cm))
    print("grid     : %d x %d x %d = %d cells @ %.1f m" % (nx, ny, nz, nx * ny * nz, CELL))
    print("expected : %d snapshots (%.0f s / %.1f s)"
          % (SIM_TIME / SAVE_DT, SIM_TIME, SAVE_DT))
    print("\nNEXT\n  ros2 run gaden_preprocessing preprocessing --ros-args -p projectPath:=%s"
          % CFG)
    print("  python3 scripts/v4/check_src_v4.py %s" % CFG)


if __name__ == "__main__":
    main()
