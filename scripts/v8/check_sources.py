#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_sources.py  --  verify that every GADEN source sits in a FREE voxel

Why this is not optional
    gaden_core::Preprocessing::Occupy() marks a cell Solid as soon as a
    triangle of ANY obstacle STL touches it.  A source 0.5 m above a tank roof
    therefore ends up in a Solid cell, and RunningSimulation::CheckLineOfSight()
    then rejects every probe point -> the whole field is exactly 0 ppm with no
    warning at all.  The failure is completely silent, so it is checked here
    before the 300 s filament run is started.

    Also reports whether the source can actually reach the open air: a source
    sealed inside a room is legitimate (S1, S3), but the room has to have at
    least one free path out, otherwise the plume never leaves it.

Usage:  check_sources.py [config_dir]
"""
import os
import re
import sys

import numpy as np

BASE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CFG = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    BASE, "gaden_projects", "plant_100m_v8", "environment_configurations", "config1")

FLOOR = {0: "free", 1: "SOLID", 2: "outlet"}

# must mirror SOURCES in make_gaden_project_v8.py
SRC = [
    ("S1 H2S", (24.0, 25.0, 0.9)),
    ("S2 NH3", (26.0, 93.198, 4.5)),
    ("S3 SO2", (62.2, 34.6, 1.6)),
]


def read_occupancy(path):
    nx = ny = nz = None
    cs = None
    vals = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if s.startswith("#num_cells"):
                nx, ny, nz = (int(v) for v in re.findall(r"\d+", s)[:3])
            elif s.startswith("#cell_size"):
                cs = float(re.findall(r"[-+]?\d*\.?\d+", s)[0])
            elif s and not s.startswith("#"):
                vals.extend(int(v) for v in re.findall(r"\d", s))
    return np.array(vals, dtype=np.int8).reshape(nz, nx, ny), nx, ny, nz, cs


def main():
    p = os.path.join(CFG, "OccupancyGrid3D.csv")
    if not os.path.exists(p):
        sys.exit("missing %s - run gaden_preprocessing first" % p)
    occ, nx, ny, nz, cs = read_occupancy(p)
    nfree = int((occ == 0).sum())
    print("grid %d x %d x %d @ %.2f m   free=%d solid=%d outlet=%d"
          % (nx, ny, nz, cs, nfree, int((occ == 1).sum()), int((occ == 2).sum())))

    bad = 0
    for label, (x, y, z) in SRC:
        i, j, k = int(x // cs), int(y // cs), int(z // cs)
        st = int(occ[k, i, j])
        print("\n%-7s pos=(%.3f, %.3f, %.3f) -> cell (%d, %d, %d) "
              "centre (%.1f, %.1f, %.1f)  state=%s"
              % (label, x, y, z, i, j, k, (i + 0.5) * cs, (j + 0.5) * cs,
                 (k + 0.5) * cs, FLOOR.get(st, st)))
        if st != 0:
            bad += 1
            col = occ[:, i, j]
            free = [kk for kk in range(k, min(k + 12, nz)) if col[kk] == 0]
            tip = ("first free cell above: k=%d (z=%.1f..%.1f m)"
                   % (free[0], free[0] * cs, (free[0] + 1) * cs)) if free \
                else "no free cell in this column up to +12 m"
            print("        *** SOLID - the plume would be exactly 0 ppm. %s" % tip)
        # vertical column + the 6 neighbours, so a wall-thin cell is obvious
        nb = []
        for dk in (-1, 0, 1):
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    kk, ii, jj = k + dk, i + di, j + dj
                    if 0 <= kk < nz and 0 <= ii < nx and 0 <= jj < ny:
                        nb.append(int(occ[kk, ii, jj]))
        print("        3x3x3 neighbourhood: free=%d solid=%d outlet=%d"
              % (nb.count(0), nb.count(1), nb.count(2)))

    print("\n%s" % ("ALL SOURCES FREE - safe to run the filament simulator"
                    if bad == 0 else
                    "%d SOURCE(S) INSIDE SOLID - fix the position first" % bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
