#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
snap_sources.py -- put every declared gas-source position on the CENTRE of the
voxel it actually releases into, in all four places that carry the coordinates.

Why
  GADEN 3.0 (gaden_core/src/Environment.cpp):
    coordsToIndices(p)    = (p - minCoord) / cellSize   -> glm::ivec3 (trunc)
    coordsOfCellCenter(i) = minCoord + (i + 0.5) * cellSize
  PointSource::Emit() returns sourcePosition verbatim, so the filament kernel is
  born at the float you typed, while the concentration you read back belongs to
  the containing voxel. A source declared on a cell FACE (offset exactly 0.5 m
  on every axis) has its kernel born at the corner where eight cells meet: the
  peak is split eight ways, the cell you sample under-reports, and one ULP of
  float noise can flip it into the neighbouring cell.

Rule
  idx = floor((p - minCoord) / cellSize)      # the cell that contains p
  new = minCoord + (idx + 0.5) * cellSize     # its geometric centre
  -> |offset| becomes 0.000 on every axis, and idx is invariant to +-0.499 m.

Touched files (dry-run by default, --apply to write)
  1. gaden_projects/<proj>/.../simulations/*/sim.yaml          : position:
  2. ros2_ws/src/click_nav_v8/config/gas_scenarios.json        : sources arrays
  3. ros2_ws/src/click_nav_v8/click_nav_v8/plume_viz.py        : FALLBACK_SOURCES

Usage
  python3 snap_sources.py            # report only
  python3 snap_sources.py --apply    # rewrite, then re-run the simulation
"""
import glob
import json
import math
import os
import re
import sys

BASE = "/home/cdb/uav_dog_plume"
PROJ_DIR = os.path.join(BASE, "gaden_projects")
PKG = os.path.join(BASE, "ros2_ws/src/click_nav_v8")
SCEN_JSON = os.path.join(PKG, "config/gas_scenarios.json")
PLUME_PY = os.path.join(PKG, "click_nav_v8/plume_viz.py")

# scene id -> GADEN project; the voxel grid of each project is read from its
# own OccupancyGrid3D.csv header, so nothing here can drift from the geometry.
# v8 is DELIBERATELY excluded: its three positions are the delivered set that
# every v8 snapshot/threshold/report was produced from.  Only v4 is re-centred.
SCENE_PROJ = {"v4": "plant_v4"}

APPLY = "--apply" in sys.argv

# Scenario whose whole point is "the SAME coordinates on a different map must give
# a different field" -- snapping it would defeat the test, so it keeps the v8
# numbers verbatim.
SKIP_SCENARIOS = {"v4_gauss_v8coords"}


def grid_of(proj):
    cfgs = sorted(glob.glob(os.path.join(
        PROJ_DIR, proj, "environment_configurations", "config*")))
    for cfg in cfgs:
        path = os.path.join(cfg, "OccupancyGrid3D.csv")
        if not os.path.exists(path):
            continue
        hdr = {}
        with open(path) as f:
            for _ in range(4):
                ln = f.readline()
                hdr[ln.split()[0].lstrip("#")] = ln.split()[1:]
        nx, ny, nz = (int(v) for v in hdr["num_cells"])
        cell = float(hdr["cell_size(m)"][0])
        mn = [float(v) for v in hdr["env_min(m)"]]
        return cfg, (nx, ny, nz), cell, mn
    raise SystemExit("no OccupancyGrid3D.csv under %s" % proj)


def snap(p, cell, mn):
    idx = tuple(int(math.floor((p[i] - mn[i]) / cell)) for i in range(3))
    ctr = tuple(mn[i] + (idx[i] + 0.5) * cell for i in range(3))
    return idx, ctr


def fmt(v):
    s = ("%.3f" % v).rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def main():
    grids = {}
    for scene, proj in SCENE_PROJ.items():
        cfg, shape, cell, mn = grid_of(proj)
        grids[scene] = {"cfg": cfg, "shape": shape, "cell": cell, "mn": mn}
        print("grid %-4s <- %-16s %dx%dx%d @%.3g  min (%.4g, %.4g, %.4g)"
              % (scene, proj, shape[0], shape[1], shape[2], cell, mn[0], mn[1], mn[2]))
    print()

    # ---- 1. sim.yaml -----------------------------------------------------
    print("1) sim.yaml")
    for scene, proj in SCENE_PROJ.items():
        g = grids[scene]
        cfg, cell, mn = g["cfg"], g["cell"], g["mn"]
        for sy in sorted(glob.glob(os.path.join(cfg, "simulations", "*", "sim.yaml"))):
            txt = open(sy, encoding="utf-8").read()
            m = re.search(r"^\s*position:\s*\[([^\]]+)\]", txt, re.M)
            if not m:
                continue
            old = tuple(float(v) for v in m.group(1).split(","))
            idx, ctr = snap(old, cell, mn)
            d = math.dist(old, ctr)
            name = os.path.basename(os.path.dirname(sy))
            print("   %-14s (%7.3f,%8.3f,%6.3f) -> (%6.2f,%7.2f,%5.2f)  idx %s  |d|=%.3f"
                  % (name, old[0], old[1], old[2], ctr[0], ctr[1], ctr[2], idx, d))
            if APPLY and d > 1e-6:
                new = "[%s, %s, %s]" % tuple(fmt(v) for v in ctr)
                txt = re.sub(r"(^\s*position:\s*)\[[^\]]+\]",
                             lambda mm: mm.group(1) + new, txt, count=1, flags=re.M)
                open(sy, "w", encoding="utf-8").write(txt)

    # ---- 2. gas_scenarios.json -------------------------------------------
    print("\n2) gas_scenarios.json")
    lines = open(SCEN_JSON, encoding="utf-8").read().split("\n")
    scene = None
    cur_key = None
    src_re = re.compile(
        r'^(\s*\[")([A-Za-z0-9_]+)("\s*,\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)'
        r'(\s*,\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)(\s*\],?\s*)$')
    sc_re = re.compile(r'^\s*"scene"\s*:\s*"(\w+)"')
    key_re = re.compile(r'^\s{4}"(\w+)"\s*:\s*\{\s*$')
    changed = 0
    for n, ln in enumerate(lines):
        mk = key_re.match(ln)
        if mk:
            cur_key = mk.group(1)
            continue
        ms = sc_re.match(ln)
        if ms:
            scene = ms.group(1)
            continue
        m = src_re.match(ln)
        if not m or scene not in grids:
            continue
        if cur_key in SKIP_SCENARIOS:
            print("   L%-4d %-4s %-16s skipped (%s keeps the v8 coords on purpose)"
                  % (n + 1, scene, m.group(2), cur_key))
            continue
        old = tuple(float(m.group(i)) for i in (4, 6, 8))
        cell, mn = grids[scene]["cell"], grids[scene]["mn"]
        idx, ctr = snap(old, cell, mn)
        d = math.dist(old, ctr)
        if d > 1e-6:
            print("   L%-4d %-4s %-16s (%7.3f,%8.3f,%6.3f) -> (%6.2f,%7.2f,%5.2f)"
                  % (n + 1, scene, m.group(2), old[0], old[1], old[2], ctr[0], ctr[1], ctr[2]))
            if APPLY:
                lines[n] = (m.group(1) + m.group(2) + m.group(3)
                            + ", ".join([fmt(ctr[0]), fmt(ctr[1]), fmt(ctr[2])])
                            + m.group(9)
                            + m.group(10) + m.group(11))
                changed += 1
        else:
            print("   L%-4d %-4s %-16s already centred" % (n + 1, scene, m.group(2)))
    if APPLY and changed:
        open(SCEN_JSON, "w", encoding="utf-8").write("\n".join(lines))
    json.load(open(SCEN_JSON, encoding="utf-8"))  # syntax gate

    # ---- 3. plume_viz.py FALLBACK_SOURCES --------------------------------
    print("\n3) plume_viz.py FALLBACK_SOURCES (v8 grid)")
    if "v8" not in grids:
        print("   skipped: v8 positions are frozen at the delivered values "
              "(see scripts/v8/make_gaden_project_v8.py header)")
        print("\n%s (%d fallback sources)" % ("applied" if APPLY else "dry-run; add --apply", 0))
        return 0
    txt = open(PLUME_PY, encoding="utf-8").read()
    fb_re = re.compile(
        r'^(\s*\(")([A-Za-z0-9_]+)(",\s*)([-+0-9.eE]+)(\s*,\s*)([-+0-9.eE]+)'
        r'(\s*,\s*)([-+0-9.eE]+)(\s*,.*)$', re.M)
    cell, mn = grids["v8"]["cell"], grids["v8"]["mn"]

    def repl(mm):
        old = tuple(float(mm.group(i)) for i in (4, 6, 8))
        idx, ctr = snap(old, cell, mn)
        print("   %-6s (%7.3f,%8.3f,%6.3f) -> (%6.2f,%7.2f,%5.2f)"
              % (mm.group(2), old[0], old[1], old[2], ctr[0], ctr[1], ctr[2]))
        return (mm.group(1) + mm.group(2) + mm.group(3)
                + ", ".join([fmt(ctr[0]), fmt(ctr[1]), fmt(ctr[2])])
                + mm.group(9))

    new_txt, nsub = fb_re.subn(repl, txt)
    if APPLY and nsub:
        open(PLUME_PY, "w", encoding="utf-8").write(new_txt)

    print("\n%s (%d fallback sources)" % ("applied" if APPLY else "dry-run; add --apply", nsub))
    if APPLY:
        print("next: re-run preprocessing is NOT needed (bbox unchanged); "
              "re-run the filament simulation, then align_source_voxel.py must show |d|=0.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
