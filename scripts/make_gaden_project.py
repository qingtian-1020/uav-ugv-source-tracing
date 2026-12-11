#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_gaden_project.py

Build the GADEN project tree for the 100 m x 100 m chemical plant from the
artefacts already produced by the OpenFOAM pipeline:

    cfd/site_100m/constant/triSurface/*.stl   obstacle geometry
    cfd/wind_at_cell_centers.csv              1 m CFD wind field

Layout produced (mirrors third_party/gaden/test_env/scenarios/outdoors):

    gaden_projects/plant_100m/
        gaden.gproj
        cad_models/
            bounds.stl              <- 5-face shell 0..100 x 0..100 x 0..30
            workshop_102.stl        <- symlinks to the CFD triSurface files
            containers.stl
            building_c.stl
            tank_t1.stl
            tank_t2.stl
            bund.stl
        wind_simulations/
            wind_0.csv              <- symlink to cfd/wind_at_cell_centers.csv
        environment_configurations/config1/
            config.yaml
            scenes/scene1.yaml
            simulations/sim_pocl3/sim.yaml
            simulations/sim_toluene/sim.yaml
            wind/  OccupancyGrid3D.csv      <- written later by preprocessing

WHY THE BOUNDS SHELL EXISTS
    gaden_core::Preprocessing::ParseSTLModels sizes the environment from the
    UNION OF THE STL BOUNDING BOXES.  Without a shell spanning the full site the
    environment would only cover the buildings (roughly 10..90 x 10..85 x 0..12)
    and every wind CSV sample outside that box is rejected with
    "Point ... is out of bounds".  The shell also marks its outer cells as
    CellState::Outlet so filaments that leave the site are deactivated instead
    of piling up against an invisible wall.

    The shell deliberately has NO BOTTOM FACE: a bottom face would mark the
    ground layer as Outlet and any filament touching the ground would be
    deleted -- catastrophic for a dense gas that is supposed to pool.

SIGMA IS IN CENTIMETRES
    filamentInitialSigma and filamentGrowthGamma are NOT in metres.  gaden_core
    evaluates the Gaussian with

        float distance_cm = 100 * length(filament.position - samplePoint);
        ppm = ConcentrationAtCenter(filament) * exp(-distance_cm^2 / (2 sigma^2));

    and GetAABB() pads by `sigma * 3 / 100` metres, i.e. it converts sigma from
    cm to m.  So sigma is the standard deviation in cm.  Writing 0.30 while
    thinking "0.3 m" produces a 3 mm blob whose 3-sigma support (±9 mm) never
    contains a 1 m cell centre, and the entire concentration field comes back
    as exactly zero.  The shipped examples confirm the convention:
    cell_size 0.1 m <-> filamentInitialSigma 10.

    Here cell_size = 1 m, so sigma starts at 100 cm (one cell) and grows with
    filamentGrowthGamma = 200 cm^2/s, i.e. sigma^2 grows 0.02 m^2/s
    (turbulent diffusivity K ~ 0.01 m^2/s).  After 60 s sigma ~ 1.5 m,
    after 300 s sigma ~ 2.6 m.
"""
import os
import sys

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRI = os.path.join(BASE, "cfd", "site_100m", "constant", "triSurface")
# 【已废弃】本脚本建的是 gaden_projects/plant_100m，输入依赖 cfd/site_100m ——
# 该目录已不存在（现在只有 site_v4 / site_100m_v8），所以这条链路跑不通。
# 实际在用的是 scripts/v4/make_gaden_project_v4.py 与 scripts/v8/make_gaden_project_v8.py。
# 原来这里指向 cfd/wind_at_cell_centers.csv（16 MB，无场景后缀），该文件已从仓库移除，
# 改指 v8 的风场，至少尺寸（100x100）与本脚本的 SITE 一致。
WIND_CSV = os.path.join(BASE, "cfd", "wind_v8_at_cell_centers.csv")
PROJ = os.path.join(BASE, "gaden_projects", "plant_100m")

SITE = 100.0
ZTOP = 30.0
CELL = 1.0
EMPTY_POINT = (55.5, 55.5, 1.5)

# sigma0 = one cell (cm); gamma = 2K with K = 0.01 m^2/s -> 200 cm^2/s
SIGMA0_CM = 100
GAMMA = 200

MODELS = ["workshop_102", "containers", "building_c", "tank_t1", "tank_t2", "bund"]


# --------------------------------------------------------------------------
def write_bounds_stl(path):
    """ASCII STL: a 5-face shell around the whole site, each face double-sided.

    WHY DOUBLE-SIDED
        gaden_core::Preprocessing::Occupy() marks the cells a triangle passes
        through, but which of the two adjacent cell layers ends up as Outlet
        depends on the triangle's winding - effectively only the side the normal
        points away from.  With a single outward-wound shell this produced:

            Outlet = 5 970 cells = 199 per z-layer = 100 (x = 0) + 99 (y = 0)

        i.e. only the SOUTH and WEST faces were marked; x = 100, y = 100 and the
        roof were left as ordinary Free cells.  The consequence is not subtle:
        filaments that reach the north-east boundary are never flagged Outlet, so
        they are never deactivated, and they pile up against an invisible wall.
        Measured peak in the far north-east corner before the fix: 1.5e4 ppm of
        toluene at (99.5, 99.5, 0.5) - pure numerical garbage.

        Emitting every triangle twice with opposite winding makes the shell
        winding-agnostic: whichever side GADEN decides to mark, it gets marked,
        and the out-of-grid side is simply discarded.

    WHY NO BOTTOM FACE
        A bottom face would mark the ground layer Outlet, and
        RunningSimulation deactivates any filament that steps into an Outlet
        cell - a dense gas that is supposed to pool on the ground would be
        deleted the moment it touched the floor.
    """
    x0, y0, z0 = 0.0, 0.0, 0.0
    # The FAR faces must sit 1 mm INSIDE the domain, not on x = 100 / y = 100 /
    # z = 30.  gaden_core rasterises a triangle by mapping its vertices through
    # coordsToIndices(), and coordsToIndices(100) returns 100, which is >= nx and
    # is therefore silently dropped.  The result was that only the x = 0 and
    # y = 0 faces were ever marked Outlet (measured: 5 970 cells = 199 per
    # z-layer = 100 + 99), while filaments reaching the north-east boundary were
    # never deactivated and piled up against an invisible wall - a 1.5e4 ppm
    # artefact in the far corner.
    # 99.999 still yields ceil(99.999 / 1) = 100 cells, so the grid is unchanged.
    eps = 1e-3
    x1, y1, z1 = SITE - eps, SITE - eps, ZTOP - eps

    quads = [
        # (p0, p1, p2, p3, normal)  -- counter-clockwise seen from outside
        ((x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1), (-1, 0, 0)),  # x = 0
        ((x1, y0, z0), (x1, y0, z1), (x1, y1, z1), (x1, y1, z0), (1, 0, 0)),   # x = 100
        ((x0, y0, z0), (x0, y0, z1), (x1, y0, z1), (x1, y0, z0), (0, -1, 0)),  # y = 0
        ((x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1), (0, 1, 0)),   # y = 100
        ((x0, y0, z1), (x0, y1, z1), (x1, y1, z1), (x1, y0, z1), (0, 0, 1)),   # z = 30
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


# --------------------------------------------------------------------------
CONFIG_YAML = """\
# Environment definition for the 100 m chemical plant.
# Paths are resolved relative to THIS file's directory
# (environment_configurations/config1/).
models:
{models}
outlets_models:
  - ../../cad_models/bounds.stl

# Wind input: the reader appends "_{{i}}.csv", so this resolves to
#   ../../wind_simulations/wind_0.csv
unprocessed_wind_files: ../../wind_simulations/wind

# A point guaranteed to sit in free air; the flood fill starts here to decide
# which cells are reachable (Free) and which are sealed off inside solids.
empty_point: [{ex}, {ey}, {ez}]

# Must match the spacing of the wind CSV grid (--dx 1).
cell_size: {cell}

# false -> the CSV carries one position + one velocity per line (our CFD export)
# true  -> each line is only a velocity shared by the whole grid that step
uniformWind: false
"""

SCENE_YAML = """\
# Playback scene: both sources are played simultaneously by gaden_player.
# `loop` is false here on purpose -- `to` must equal the last snapshot index,
# which is only known after the filament simulation.  Run
#     python3 scripts/set_scene_loop.py
# once the simulation has finished; it rewrites this file with a loop over the
# mature part of the run.  Playing without that step makes gaden_player log
# "File ... does not exist!" on every tick once it runs off the end.
playback_initial_iteration: 0
playback_loop:
  loop: false
  from: 0
  to: 0
simulations:
  - sim: sim_pocl3
    gas_color: [1.0, 0.85, 0.15]
  - sim: sim_toluene
    gas_color: [0.20, 0.60, 1.00]
"""

SIM_POCL3 = """\
# ---------------------------------------------------------------------------
# Source 1 - phosphorus oxychloride (POCl3), liquid pool inside the workshop
# ---------------------------------------------------------------------------
source:
  sourceType: point
  position: [20.0, 25.0, 1.0]
  # GADEN GasType enum: 4 = chlorine (specific gravity 2.48, i.e. denser than
  # air -> the buoyancy term in RunningSimulation makes the filaments sink).
  # Real POCl3 vapour has SG ~5.3; chlorine is the closest entry in the enum.
  # To model it as strictly neutral, set gasType: 0.
  gasType: 4

deltaTime: 0.1
windIterationDeltaTime: 1
temperature: 298
pressure: 1

# Filament emission.  numFilaments_sec is proportional to the mass release
# rate: source 1 is 5 g/s -> 20 filaments/s, source 2 is 10 g/s -> 40.
filamentPPMcenter: 20
# CENTIMETRES, not metres.  One cell (cell_size = 1 m) per the GADEN examples.
filamentInitialSigma: {sigma}
# d(sigma^2)/dt, i.e. 2K.  200 cm^2/s => K = 0.01 m^2/s.
filamentGrowthGamma: {gamma}
filamentNoise_std: 0.02
numFilaments_sec: 20

expectedNumIterations: 3000
saveResults: true
saveDeltaTime: 0.5
preCalculateConcentrations: true

# Only one steady wind map exists, so the loop is pinned to index 0.
windLooping:
  loop: true
  from: 0
  to: 0
"""

SIM_TOLUENE = """\
# ---------------------------------------------------------------------------
# Source 2 - toluene (C7H8) venting from the roof of storage tank T1
# ---------------------------------------------------------------------------
source:
  sourceType: point
  # The physical vent is at the tank roof, z = 12 m.  The release point is put
  # at z = 13 m because GADEN's voxeliser is conservative: any 1 m cell that the
  # tank surface merely touches is marked Solid, so cell (80, 50, 12) is Solid
  # even though its centre (80.5, 50.5, 12.5) is in free air.  A source inside a
  # Solid cell produces EXACTLY ZERO concentration everywhere, because
  # CheckLineOfSight() fails from a solid cell to every sample point - the
  # symptom is a completely empty plume with no error message.  z = 13 puts the
  # source in cell k = 13, which is Free.
  position: [80.0, 50.0, 13.0]
  # Toluene VAPOUR is actually denser than air (SG = 92/29 = 3.18); it is only
  # the LIQUID that is light (0.87).  In daytime convective conditions a 12 m
  # roof vent behaves close to neutrally buoyant, which is what the scenario
  # calls for, so gasType 0 (ethanol, SG 1.038) is used to keep the plume from
  # being forced downwards.  Use gasType: 4 for a strictly density-driven run.
  gasType: 0

deltaTime: 0.1
windIterationDeltaTime: 1
temperature: 298
pressure: 1

filamentPPMcenter: 20
# CENTIMETRES, not metres.  One cell (cell_size = 1 m) per the GADEN examples.
filamentInitialSigma: {sigma}
# d(sigma^2)/dt, i.e. 2K.  200 cm^2/s => K = 0.01 m^2/s.
filamentGrowthGamma: {gamma}
filamentNoise_std: 0.02
numFilaments_sec: 40

expectedNumIterations: 3000
saveResults: true
saveDeltaTime: 0.5
preCalculateConcentrations: true

windLooping:
  loop: true
  from: 0
  to: 0
"""


def main():
    for name in MODELS:
        src = os.path.join(TRI, name + ".stl")
        if not os.path.exists(src) and not os.path.islink(src):
            sys.exit("missing obstacle STL: %s" % src)
    if not os.path.exists(WIND_CSV):
        sys.exit("missing wind CSV: %s (run scripts/_make_csv.sh first)" % WIND_CSV)

    cfg = os.path.join(PROJ, "environment_configurations", "config1")
    dirs = [
        os.path.join(PROJ, "cad_models"),
        os.path.join(PROJ, "wind_simulations"),
        os.path.join(cfg, "scenes"),
        os.path.join(cfg, "simulations", "sim_pocl3"),
        os.path.join(cfg, "simulations", "sim_toluene"),
    ]
    for d in dirs:
        os.makedirs(d, exist_ok=True)

    # --- project file -----------------------------------------------------
    with open(os.path.join(PROJ, "gaden.gproj"), "w", newline="\n") as f:
        f.write("# Gaden Project\nversionMajor: 3\nversionMinor: 0\n"
                "configurationsDirectory: environment_configurations\n")

    # --- cad models -------------------------------------------------------
    ntri = write_bounds_stl(os.path.join(PROJ, "cad_models", "bounds.stl"))
    print("bounds.stl : %d triangles (5 faces, no bottom)" % ntri)
    for name in MODELS:
        dst = os.path.join(PROJ, "cad_models", name + ".stl")
        if os.path.islink(dst) or os.path.exists(dst):
            os.remove(dst)
        os.symlink(os.path.join(TRI, name + ".stl"), dst)
        print("  linked %s.stl" % name)

    # --- wind -------------------------------------------------------------
    dst = os.path.join(PROJ, "wind_simulations", "wind_0.csv")
    if os.path.islink(dst) or os.path.exists(dst):
        os.remove(dst)
    os.symlink(WIND_CSV, dst)
    print("wind_0.csv -> %s (%.1f MB)" % (WIND_CSV, os.path.getsize(WIND_CSV) / 1e6))

    # --- yaml -------------------------------------------------------------
    models_block = "\n".join("  - ../../cad_models/%s.stl" % m for m in MODELS)
    with open(os.path.join(cfg, "config.yaml"), "w", newline="\n") as f:
        f.write(CONFIG_YAML.format(models=models_block, ex=EMPTY_POINT[0],
                                   ey=EMPTY_POINT[1], ez=EMPTY_POINT[2], cell=CELL))
    with open(os.path.join(cfg, "scenes", "scene1.yaml"), "w", newline="\n") as f:
        f.write(SCENE_YAML)
    with open(os.path.join(cfg, "simulations", "sim_pocl3", "sim.yaml"), "w",
              newline="\n") as f:
        f.write(SIM_POCL3.format(sigma=SIGMA0_CM, gamma=GAMMA))
    with open(os.path.join(cfg, "simulations", "sim_toluene", "sim.yaml"), "w",
              newline="\n") as f:
        f.write(SIM_TOLUENE.format(sigma=SIGMA0_CM, gamma=GAMMA))

    ncell = int(SITE / CELL) ** 2 * int(ZTOP / CELL)
    print()
    print("project root : %s" % PROJ)
    print("config dir   : %s" % cfg)
    print("expected env : %d x %d x %d cells = %s"
          % (int(SITE / CELL), int(SITE / CELL), int(ZTOP / CELL), format(ncell, ",")))
    print("wind points  : 300000  (must be <= %s)" % format(ncell, ","))
    print("sigma        : %d cm (== %.1f m == one cell), gamma %d cm^2/s"
          % (SIGMA0_CM, SIGMA0_CM / 100.0, GAMMA))
    print()
    print("NEXT:")
    print("  ros2 run gaden_preprocessing preprocessing --ros-args \\")
    print("      -p projectPath:=%s" % cfg)
    print("  ros2 run gaden_filament_simulator filament_simulator --ros-args \\")
    print("      -p projectPath:=%s -p simulationID:=sim_pocl3 -p sim_time:=300.0" % cfg)
    print("  python3 scripts/set_scene_loop.py     # after BOTH simulations")


if __name__ == "__main__":
    main()
