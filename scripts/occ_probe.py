#!/usr/bin/env python3
"""Print the occupancy state of individual cells.

    occ_probe.py <OccupancyGrid3D.csv> x1,y1,z1 ...

Cell i covers [i, i+1), so pass the integer cell index, not a coordinate.
"""
import re
import sys

import numpy as np

NAMES = {0: "Free", 1: "Solid", 2: "Outlet"}

vals, nx = [], None
with open(sys.argv[1]) as f:
    for line in f:
        s = line.strip()
        if s.startswith("#num_cells"):
            nx = int(re.findall(r"\d+", s)[0])
            ny = int(re.findall(r"\d+", s)[1])
            nz = int(re.findall(r"\d+", s)[2])
        elif s and not s.startswith("#"):
            vals.extend(int(v) for v in re.findall(r"\d", s))

g = np.array(vals, dtype=np.int8).reshape(nz, nx, ny)   # g[z, x, y]
print(f"grid {nx}x{ny}x{nz}")
print(f"{'cell':>12s} {'centre':>22s}  state")
for spec in sys.argv[2:]:
    x, y, z = (int(t) for t in spec.split(","))
    st = int(g[z, x, y])
    print(f"({x:3d},{y:3d},{z:3d})  ({x+0.5:6.1f},{y+0.5:6.1f},{z+0.5:6.1f})  {NAMES.get(st, st)}")
