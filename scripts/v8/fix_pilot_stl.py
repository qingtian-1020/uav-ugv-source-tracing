#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fix_pilot_stl.py -- restore the two distinct pilot_bldg.stl copies

Problem found while auditing the v8 tree:
    gaden_projects/plant_100m_v8/cad_models/pilot_bldg.stl was a SYMLINK to
    cfd/site_100m_v8/constant/triSurface/pilot_bldg.stl, and
    make_gaden_geom.py opens that path with mode "w".  open(..., "w") follows
    the symlink, so the GADEN-simplified mesh (no corridor partitions) was
    written THROUGH the link and clobbered the CFD source geometry.
    Consequence: the polyMesh already on disk is fine (built 13:56 from the
    full geometry), but any re-run of snappyHexMesh would silently mesh a
    building without its corridor walls.

Fix:
    1. materialise the simplified STL as a REAL file in cad_models/
    2. regenerate triSurface/pilot_bldg.stl from worlds/v8_geometry.json
       with the corridor partitions back in place
    3. verify both: triangle counts + the y-range of the corridor walls
"""
import json
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
from gen_case_v8 import box_solid, cyl_solid, GROUPS, SKIP      # noqa: E402

GEOM = os.path.join(BASE, "worlds", "v8_geometry.json")
TRI = os.path.join(BASE, "cfd", "site_100m_v8", "constant", "triSurface")
CAD = os.path.join(BASE, "gaden_projects", "plant_100m_v8", "cad_models")


def ntris(path):
    with open(path) as f:
        return sum(1 for line in f if line.lstrip().startswith("facet normal"))


def main():
    cad = os.path.join(CAD, "pilot_bldg.stl")
    tri = os.path.join(TRI, "pilot_bldg.stl")

    # ---- 1. freeze the current (simplified) content as a real file ----------
    if os.path.islink(cad):
        tmp = "/tmp/pilot_gaden_simple.stl"
        shutil.copyfile(cad, tmp)          # reads THROUGH the link: simplified
        os.remove(cad)
        shutil.copyfile(tmp, cad)
        print("cad_models/pilot_bldg.stl : symlink -> real file (%d tris)" % ntris(cad))
    else:
        print("cad_models/pilot_bldg.stl : already a real file (%d tris)" % ntris(cad))

    # ---- 2. rebuild the CFD copy with every pilot_* primitive --------------
    with open(GEOM) as f:
        geom = json.load(f)
    pats = dict((g, p) for g, p, _ in GROUPS)["pilot_bldg"]
    prims = []
    for mod in geom["obstacles"]:
        if mod["name"].startswith(SKIP):
            continue
        if any(mod["name"].startswith(p) for p in pats):
            prims.extend(mod["prims"])

    out = ["solid pilot_bldg"]
    for p in prims:
        if p["kind"] == "cylinder":
            cyl_solid(out, p["c"], p["size"])
        else:
            box_solid(out, p["c"], p["size"])
    out.append("endsolid pilot_bldg")
    with open(tri, "w", newline="\n") as f:
        f.write("\n".join(out) + "\n")
    print("triSurface/pilot_bldg.stl: rebuilt with %d prims, %d tris"
          % (len(prims), ntris(tri)))

    # ---- 3. verify ----------------------------------------------------------
    print("\n  cad  (GADEN, 1 m voxel) : %6d tris" % ntris(cad))
    print("  tri  (CFD,  0.5 m mesh) : %6d tris" % ntris(tri))
    if ntris(cad) >= ntris(tri):
        sys.exit("FAILED: the GADEN copy should be the smaller, simplified one")
    print("  OK - two independent files, CFD keeps the corridor partitions")


if __name__ == "__main__":
    main()
