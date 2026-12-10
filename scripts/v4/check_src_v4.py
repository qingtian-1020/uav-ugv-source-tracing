#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_src_v4.py <config1 dir>  --  is the source inside a FREE GADEN voxel?

GADEN's voxeliser marks every cell a triangle merely touches as solid.  A source
that lands in one returns exactly 0 ppm to every probe, with no error message.
This reads the built OccupancyGrid3D.csv and answers the question directly.

Cell state in the file: 0 = Free, 1 = Occupied, 2 = Outlet.
"""
import sys

SRC = (22.0, -19.5, 0.6)         # must match sim.yaml
# South-east wind: the plume runs north-west, so walk the (-1,+1) axis from the
# tank towards the main road and the corridor between the two workshops.  Two
# points MUST come back Occupied as a control (the tank shell and its interior).
S = 0.70710678
PROBES = [(22.0, -21.5, 0.6),    # 0.5 m off the shell -> expect Occupied
          SRC,                   # first free voxel off the shell
          (23.4, -24.4, 0.6),    # tank SE face, upwind side -> expect Occupied
          (22.0 - 5 * S, -19.5 + 5 * S, 0.6),
          (22.0 - 10 * S, -19.5 + 10 * S, 0.6),   # entering the main road
          (22.0 - 15 * S, -19.5 + 15 * S, 0.6),   # inside the 9 m main road
          (22.0 - 20 * S, -19.5 + 20 * S, 0.6),
          (22.0 - 25 * S, -19.5 + 25 * S, 0.6),   # main road north wall
          (22.0 - 30 * S, -19.5 + 30 * S, 0.6),   # A/B corridor mouth
          (22.0 - 35 * S, -19.5 + 35 * S, 0.6),
          (22.0 - 40 * S, -19.5 + 40 * S, 0.6),   # deep in the corridor
          (22.0 - 10 * S, -19.5 + 10 * S, 3.5),   # drone altitude, above the walls
          (22.0 - 10 * S, -19.5 + 10 * S, 6.5),
          (22.0, -23.0, 0.6),    # inside the tank -> expect Occupied
          (0.0, 4.0, 1.5)]       # empty_point, must be Free


def main():
    cfg = sys.argv[1] if len(sys.argv) > 1 else \
        "/home/cdb/uav_dog_plume/gaden_projects/plant_v4/environment_configurations/config1"
    path = cfg + "/OccupancyGrid3D.csv"
    with open(path) as f:
        lines = f.read().split("\n")

    hdr = {}
    for ln in lines[:6]:
        if ln.startswith("#"):
            k = ln.split()[0].lstrip("#")
            hdr[k] = ln.split()[1:]
    nx, ny, nz = (int(v) for v in hdr["num_cells"])
    cell = float(hdr["cell_size(m)"][0])
    mn = [float(v) for v in hdr["env_min(m)"]]
    print("grid %d x %d x %d @ %.2f m   min (%.1f, %.1f, %.1f)"
          % (nx, ny, nz, cell, mn[0], mn[1], mn[2]))

    cells = {}
    x = y = z = 0
    for ln in lines[4:]:
        ln = ln.strip()
        if not ln:
            continue
        if ln == ";":
            z += 1
            x = 0
            y = 0
            continue
        for tok in ln.split():
            cells[(x, y, z)] = int(tok)
            y += 1
        x += 1
        y = 0
    print("parsed %d cells (expect %d)" % (len(cells), nx * ny * nz))

    name = {0: "Free", 1: "Occupied", 2: "Outlet"}
    for p in PROBES:
        i = int((p[0] - mn[0]) // cell)
        j = int((p[1] - mn[1]) // cell)
        k = int((p[2] - mn[2]) // cell)
        st = cells.get((i, j, k), -1)
        tag = "SOURCE" if p is SRC else "probe "
        print("%s (%6.1f,%5.1f,%4.1f) -> cell (%3d,%3d,%2d) = %-8s %s"
              % (tag, p[0], p[1], p[2], i, j, k, name.get(st, "?"),
                 "" if st == 0 else "  <-- not free"))

    n_free = sum(1 for v in cells.values() if v == 0)
    n_out = sum(1 for v in cells.values() if v == 2)
    print("\nfree %d (%.1f%%)  occupied %d  outlet %d"
          % (n_free, 100.0 * n_free / len(cells),
             sum(1 for v in cells.values() if v == 1), n_out))
    if cells.get(tuple(int((SRC[i] - mn[i]) // cell) for i in range(3))) != 0:
        print("FAIL: source is not in a free voxel - move it before simulating")
        return 1
    print("OK: source is in a free voxel")
    return 0


if __name__ == "__main__":
    sys.exit(main())
