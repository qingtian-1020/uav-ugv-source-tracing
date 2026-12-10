#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_gaden_geom.py -- obstacle STLs for the GADEN voxeliser of plant v8

It copies the seven CFD obstacle STLs and rebuilds ONE of them:

    cad_models/pilot_bldg.stl = the pilot building WITHOUT the two corridor
                                partition walls (pilot_corridor_S / _N)

WHY THE CORRIDOR WALLS HAVE TO GO
    Preprocessing::Occupy() marks a cell Obstacle as soon as the cell box
    overlaps ANY triangle (triBoxOverlap with halfCellSize).  The corridor is
    1.70 m wide and its walls are 0.30 m thick, so at cell_size = 1 m the wall
    planes at y = 38.15 and y = 39.85 both fall inside cells y = 38 and y = 39
    and swallow them.  The corridor then has ZERO free cells and the flood fill
    from empty_point never reaches the main hall: the whole hall comes back
    Obstacle, so source S3 would emit into a solid block and the field would be
    exactly 0 ppm everywhere (measured before the fix: 27/27 solid cells in the
    3x3x3 block around S3).

    Dropping those two 0.3 m partitions is the standard sub-grid homogenisation:
    the hall, the corridor and the lab strip become one connected volume, which
    is what a 1 m grid can represent.  The CFD mesh keeps the walls, so the wind
    field still knows the corridor exists (its indoor velocity is ~0.01 m/s).

    Everything else - external shell, doors, roofs, warehouse, tanks, bund,
    containers, fences - is byte-identical to the CFD triSurface set.

Usage:  make_gaden_geom.py
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
from gen_case_v8 import box_solid, cyl_solid          # noqa: E402

GEOM = os.path.join(BASE, "worlds", "v8_geometry.json")
TRI = os.path.join(BASE, "cfd", "site_100m_v8", "constant", "triSurface")
CAD = os.path.join(BASE, "gaden_projects", "plant_100m_v8", "cad_models")

MODELS = ["prod_bldg", "util_bldg", "containers", "dike", "tanks", "fences"]
DROP = ("pilot_corridor",)


def main():
    with open(GEOM) as f:
        geom = json.load(f)
    os.makedirs(CAD, exist_ok=True)

    for m in MODELS:
        src = os.path.join(TRI, m + ".stl")
        dst = os.path.join(CAD, m + ".stl")
        if os.path.islink(dst) or os.path.exists(dst):
            os.remove(dst)
        os.symlink(src, dst)
        print("  link  %-12s -> %s" % (m + ".stl", src))

    prims, dropped = [], []
    for mod in geom["obstacles"]:
        if not mod["name"].startswith("pilot_"):
            continue
        if mod["name"].startswith(DROP):
            dropped.append(mod["name"])
            continue
        prims.extend(mod["prims"])

    out = ["solid pilot_bldg"]
    for p in prims:
        if p["kind"] == "cylinder":
            cyl_solid(out, p["c"], p["size"])
        else:
            box_solid(out, p["c"], p["size"])
    out.append("endsolid pilot_bldg")
    path = os.path.join(CAD, "pilot_bldg.stl")
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(out) + "\n")

    print("\n  wrote %s (%d primitives, %d triangles)"
          % (path, len(prims), (len(out) - 2) // 7))
    print("  dropped for the 1 m voxel grid: %s" % ", ".join(dropped))


if __name__ == "__main__":
    main()
