#!/usr/bin/env python3
"""Report the occupancy statistics of a GADEN OccupancyGrid3D.csv."""
import re
import sys
import numpy as np
from collections import Counter

path = sys.argv[1]
vals = []
with open(path) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        vals.extend(int(v) for v in re.findall(r"\d+", line))

a = np.array(vals, dtype=np.int8)
print("total cells:", a.size)
names = {0: "Free", 1: "Solid", 2: "Outlet"}
for k, v in sorted(Counter(a.tolist()).items()):
    print(f"  {names.get(k, k):8s} ({k}): {v:8d}  {100.0*v/a.size:6.2f}%")

nz = 30
ny = 100
nx = 100
if a.size == nx * ny * nz:
    g = a.reshape(nz, ny, nx)
    print("\nSolid cells per z-slice:")
    for z in range(nz):
        s = int((g[z] == 1).sum())
        o = int((g[z] == 2).sum())
        if s or o:
            print(f"  z={z:2d}: solid={s:5d} outlet={o:5d}")
    print("\nx-z section at y=25 (workshop):")
    for z in range(14, -1, -1):
        print(f"  z={z:2d} " + "".join(".#o"[int(g[z, 25, x])] for x in range(0, 60)))
    print("\nx-z section at y=50 (tank row):")
    for z in range(14, -1, -1):
        print(f"  z={z:2d} " + "".join(".#o"[int(g[z, 50, x])] for x in range(60, 100)))
