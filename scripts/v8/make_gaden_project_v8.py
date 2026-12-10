#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_gaden_project_v8.py  --  GADEN project for chemical_plant_v8 with 3 sources

Consumes what the CFD stage already produced:

    cfd/site_100m_v8/constant/triSurface/*.stl   obstacle geometry (same STLs
                                                 snappy snapped to)
    cfd/wind_v8_at_cell_centers.csv              1 m CFD wind field

and writes

    gaden_projects/plant_100m_v8/
        gaden.gproj
        cad_models/            bounds.stl + 7 obstacle STLs (symlinks)
        wind_simulations/      wind_0.csv (symlink)
        environment_configurations/config1/
            config.yaml
            scenes/scene1.yaml
            simulations/sim_s1_h2s/sim.yaml
            simulations/sim_s2_nh3/sim.yaml
            simulations/sim_s3_so2/sim.yaml

THREE THINGS THAT ARE EASY TO GET WRONG
---------------------------------------
1. GADEN has no H2S / NH3 / SO2 in its GasType enum (only 14 species).  The
   enum only feeds one physical quantity - the specific gravity used by the
   buoyancy term - so each gas is mapped to the enum entry with the closest
   specific gravity (see GAS_MAP below).  The mapping is exact enough for the
   plume to sink or rise correctly, and it is the only choice available.

2. filamentInitialSigma is in CENTIMETRES, and filamentGrowthGamma is
   d(sigma^2)/dt in cm^2/s:
       RunningSimulation.cpp:  sigma += gamma / (2*sigma) * dt
   The user specification is in metres ("radius 0.30 m, growth 0.30 m/s^2"),
   so it is converted here and the conversion is printed.

3. The source must sit in a FREE voxel.  GADEN's voxeliser marks every cell a
   triangle merely touches as solid, so a source 1 mm above a tank roof is
   inside a solid cell and CheckLineOfSight() then fails to every probe ->
   EXACTLY ZERO concentration and no error message.  check_sources.py verifies
   this against the built OccupancyGrid3D.csv, and S2 is lifted from the
   physical vent height z = 3.5 m to the first free cell if needed.
"""
import os
import sys

BASE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TRI = os.path.join(BASE, "cfd", "site_100m_v8", "constant", "triSurface")
WIND_CSV = os.path.join(BASE, "cfd", "wind_v8_at_cell_centers.csv")
PROJ = os.path.join(BASE, "gaden_projects", "plant_100m_v8")

SITE = 100.0
ZTOP = 30.0
CELL = 1.0
EMPTY_POINT = (55.5, 55.5, 1.5)      # free air between workshop, containers and pilot plant

MODELS = ["prod_bldg", "pilot_bldg", "util_bldg", "containers",
          "dike", "tanks", "fences"]

# name, chemistry, position (m), filaments/s, ppm, sigma0 (m), growth (m/s^2),
# colour (RGB, as used by gaden_player's rviz markers), GasType enum
#
# NOTE (2026-12-06): these positions are the DELIVERED v8 set and are kept
# as-is.  They are not on cell centres (24.0/25.0 sits on the corner shared by
# eight 1 m cells, so the source kernel is split eight ways and the source cell
# reads ~40% of the peak).  That is a known, accepted property of the v8 field:
# every v8 delivery, snapshot and threshold was produced from it.  Only v4 was
# re-centred onto voxel centres -- see scripts/align_source_voxel.py and
# docs/34_source_voxel_alignment.html.
SOURCES = [
    dict(key="s1_h2s", label="S1 indoor heavy gas H2S",
         pos=(24.0, 25.0, 0.9), nfil=130, ppm=100, sigma0=0.30, growth=0.30,
         rgb=(1.00, 0.15, 0.15),
         # H2S MW 34.08 -> SG 1.175 ; propanol SG 1.23 is the closest enum entry
         gas=3, gas_name="propanol (H2S proxy, SG 1.23 vs 1.18)"),
    dict(key="s2_nh3", label="S2 tank-top NH3",
         # physical vent is 0.5 m above the T5 roof (z = 3.5), but cell k = 3
         # is touched by the tank top and is therefore SOLID -> lifted to the
         # centre of the first free cell above, k = 4 (z = 4.5).  See
         # check_sources.py; the offset is the 1 m voxel, not the physics.
         pos=(26.0, 93.198, 4.5), nfil=90, ppm=90, sigma0=0.40, growth=0.30,
         rgb=(0.15, 0.40, 1.00),
         # NH3 MW 17.03 -> SG 0.587 ; methane SG 0.554 is the closest (buoyant)
         gas=1, gas_name="methane (NH3 proxy, SG 0.554 vs 0.587)"),
    dict(key="s3_so2", label="S3 pilot-plant hall SO2",
         pos=(62.2, 34.6, 1.6), nfil=70, ppm=100, sigma0=0.20, growth=0.30,
         rgb=(0.15, 0.80, 0.30),
         # SO2 MW 64.07 -> SG 2.21 ; chlorine SG 2.48 is the closest (dense)
         gas=4, gas_name="chlorine (SO2 proxy, SG 2.48 vs 2.21)"),
]

SIM_TIME = 180.0
DT = 0.1
SAVE_DT = 2.0
# A filament older than ~1 min is wider than the visible plume; capping sigma
# keeps both the picture and the simulation time sane (see the yaml note).
MAX_SIGMA_CM = 400


# ---------------------------------------------------------------------------
def write_bounds_stl(path):
    """5-face shell (no bottom) marking the domain edge as Outlet.

    Double-sided on purpose: gaden_core::Occupy() marks the cells on the side
    the triangle normal points AWAY from, so a single outward-wound shell only
    flags the x=0 / y=0 faces and lets filaments pile up against an invisible
    wall in the NE corner (measured: 1.5e4 ppm of pure artefact).  The far
    faces sit 1 mm inside the domain because coordsToIndices(100) returns 100,
    which is outside the grid and is silently dropped.
    """
    eps = 1e-3
    x0 = y0 = z0 = 0.0
    x1, y1, z1 = SITE - eps, SITE - eps, ZTOP - eps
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


CONFIG_YAML = """\
# Environment for the 100 m x 100 m plant, chemical_plant_v8.world.
# Paths are resolved relative to THIS file's directory (config1/).
models:
{models}
outlets_models:
  - ../../cad_models/bounds.stl

# The reader appends "_{{i}}.csv", so this resolves to wind_simulations/wind_0.csv
unprocessed_wind_files: ../../wind_simulations/wind

# A point guaranteed to sit in free air; the flood fill starts here to decide
# which cells are reachable (Free) and which are sealed inside solids.
empty_point: [{ex}, {ey}, {ez}]

# Must match the spacing of the wind CSV grid (--dx 1).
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
  # Release point, metres, GADEN frame (identical to the Gazebo world frame).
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
# CENTIMETRES.  {sigma0_m} m requested -> {sigma_cm} cm.
filamentInitialSigma: {sigma_cm}
# d(sigma^2)/dt in cm^2/s.  Requested growth {growth} m/s^2 is read as
# d(sigma)/dt = {growth} m/s at sigma0, i.e. gamma = 2*sigma0*(dsigma/dt)
# = {gamma_si} m^2/s = {gamma_cm} cm^2/s.
filamentGrowthGamma: {gamma_cm}
# Upper bound on sigma [cm].  sigma grows as sqrt(2*gamma*t); at
# gamma = 1800 cm2/s a 704 s old filament would reach 15.9 m, which is
# wider than the plume itself and makes preCalculateConcentrations
# (cost = O(N * sigma^3) per snapshot) unusable.  The cap keeps the
# mixing length at the plume scale; total released mass is unchanged
# because a filament's peak concentration is normalised by sigma^3.
filamentMaxSigma: {max_sigma}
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


def main():
    for m in MODELS:
        src = os.path.join(TRI, m + ".stl")
        if not os.path.exists(src):
            sys.exit("missing obstacle STL: %s" % src)
    if not os.path.exists(WIND_CSV):
        sys.exit("missing wind CSV: %s" % WIND_CSV)

    cfg = os.path.join(PROJ, "environment_configurations", "config1")
    for d in [os.path.join(PROJ, "cad_models"),
              os.path.join(PROJ, "wind_simulations"),
              os.path.join(cfg, "scenes")] + \
             [os.path.join(cfg, "simulations", "sim_" + s["key"]) for s in SOURCES]:
        os.makedirs(d, exist_ok=True)

    with open(os.path.join(PROJ, "gaden.gproj"), "w", newline="\n") as f:
        f.write("# Gaden Project\nversionMajor: 3\nversionMinor: 0\n"
                "configurationsDirectory: environment_configurations\n")

    ntri = write_bounds_stl(os.path.join(PROJ, "cad_models", "bounds.stl"))
    print("bounds.stl : %d triangles (5 faces, no bottom, double sided)" % ntri)
    # pilot_bldg.stl is NOT a symlink: make_gaden_geom.py rebuilds it without
    # the 1.7 m corridor partitions, which a 1 m voxel grid cannot resolve.
    for m in MODELS:
        dst = os.path.join(PROJ, "cad_models", m + ".stl")
        if m == "pilot_bldg":
            if not os.path.exists(dst):
                sys.exit("missing %s - run scripts/v8/make_gaden_geom.py first" % dst)
            print("  %-12s kept (rebuilt without corridor partitions)" % "pilot_bldg.stl")
            continue
        if os.path.islink(dst) or os.path.exists(dst):
            os.remove(dst)
        os.symlink(os.path.join(TRI, m + ".stl"), dst)
        print("  %-12s -> %s" % (m + ".stl", os.path.join(TRI, m + ".stl")))

    dst = os.path.join(PROJ, "wind_simulations", "wind_0.csv")
    if os.path.islink(dst) or os.path.exists(dst):
        os.remove(dst)
    os.symlink(WIND_CSV, dst)
    print("wind_0.csv -> %s (%.1f MB)"
          % (WIND_CSV, os.path.getsize(WIND_CSV) / 1e6))

    models_block = "\n".join("  - ../../cad_models/%s.stl" % m for m in MODELS)
    with open(os.path.join(cfg, "config.yaml"), "w", newline="\n") as f:
        f.write(CONFIG_YAML.format(models=models_block, ex=EMPTY_POINT[0],
                                   ey=EMPTY_POINT[1], ez=EMPTY_POINT[2],
                                   cell=CELL))

    lines = [
        "# Playback scene: the three sources are played simultaneously by",
        "# gaden_player.  Colours are the ones required by the scenario:",
        "#   S1 H2S  RED      S2 NH3  BLUE      S3 SO2  GREEN",
        "# Regenerate with scripts/v8/set_scene_loop_v8.py after every re-run:",
        "# `to` must match the snapshot count, `from` must sit late enough that",
        "# the plume is mature (iteration 0 has an empty field).",
        "playback_initial_iteration: 0",
        "playback_loop:",
        "  loop: false",
        "  from: 0",
        "  to: 0",
        "simulations:",
    ]
    for s in SOURCES:
        lines.append("  - sim: sim_%s" % s["key"])
        lines.append("    gas_color: [%.2f, %.2f, %.2f]" % s["rgb"])
    with open(os.path.join(cfg, "scenes", "scene1.yaml"), "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    print("\n%-6s %-8s %-22s %-6s %-5s %-9s %-12s %s"
          % ("sim", "gas", "position", "fil/s", "ppm", "sigma0(cm)", "gamma(cm2/s)", "colour"))
    for s in SOURCES:
        sigma_cm = s["sigma0"] * 100.0
        gamma_si = 2 * s["sigma0"] * s["growth"]
        txt = SIM_YAML.format(
            label=s["label"], px=s["pos"][0], py=s["pos"][1], pz=s["pos"][2],
            gas=s["gas"], gas_name=s["gas_name"], dt=DT, ppm=s["ppm"],
            sigma0_m=s["sigma0"], sigma_cm=int(round(sigma_cm)),
            growth=s["growth"], gamma_si=gamma_si, gamma_cm=int(round(gamma_si * 1e4)),
            nfil=s["nfil"], iters=int(round(SIM_TIME / DT)), save_dt=SAVE_DT,
            max_sigma=MAX_SIGMA_CM)
        path = os.path.join(cfg, "simulations", "sim_" + s["key"], "sim.yaml")
        with open(path, "w", newline="\n") as f:
            f.write(txt)
        print("%-6s %-8s %-22s %-6d %-5d %-11.0f %-12d %s"
              % ("sim_" + s["key"], s["gas_name"].split()[0],
                 "(%.1f, %.1f, %.1f)" % s["pos"], s["nfil"], s["ppm"],
                 sigma_cm, gamma_si * 1e4, s["rgb"]))

    print("\nproject : %s" % PROJ)
    print("config  : %s" % cfg)
    print("expected: %d snapshots per sim (%.0f s / %.1f s)"
          % (SIM_TIME / SAVE_DT, SIM_TIME, SAVE_DT))
    print("\nNEXT")
    print("  ros2 run gaden_preprocessing preprocessing --ros-args -p projectPath:=%s" % cfg)
    print("  python3 scripts/v8/check_sources.py      # source must be in a FREE voxel")


if __name__ == "__main__":
    main()
