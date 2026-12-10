#!/usr/bin/env python3
"""Print horizontal / vertical slices of a GADEN OccupancyGrid3D.csv.

GADEN writes the grid with this loop nest (see Environment::WriteToFile):

    for height in dims.z:
        for col in dims.x:          <- dims.x is the OUTER inner loop
            for row in dims.y:      <- dims.y is the INNER loop
                outfile << atRef({col, row, height})

so the flat stream is z-major, then x, then y:
    index = z * (nx * ny) + x * ny + y
i.e. `reshape(nz, nx, ny)` gives `g[z, x, y]`, NOT `g[z, y, x]`.
Getting this wrong transposes the whole site, which looks plausible enough to
fool a quick eyeball check - hence this comment.
"""
import re
import sys
import numpy as np

path = sys.argv[1]
zlevel = int(sys.argv[2]) if len(sys.argv) > 2 else 5
mode = sys.argv[3] if len(sys.argv) > 3 else "xy"
sliceloc = int(sys.argv[4]) if len(sys.argv) > 4 else 25

vals, nx, ny, nz, cs = [], None, None, None, None
with open(path) as f:
    for line in f:
        s = line.strip()
        if s.startswith("#num_cells"):
            nx, ny, nz = map(int, re.findall(r"\d+", s)[:3])
        elif s.startswith("#cell_size"):
            cs = float(re.findall(r"[-+]?\d*\.?\d+", s)[0])
        elif s and not s.startswith("#"):
            vals.extend(int(v) for v in re.findall(r"\d", s))

a = np.array(vals, dtype=np.int8)
print(f"num_cells={nx}x{ny}x{nz}  cell_size={cs}  total={a.size}")
g = a.reshape(nz, nx, ny)          # g[z, x, y]

if mode == "xy":
    print(f"\n--- horizontal slice, z = {zlevel} m   (row = y, col = x) ---")
    print("     " + "".join(str(x // 10 % 10) for x in range(nx)))
    print("     " + "".join(str(x % 10) for x in range(nx)))
    for y in range(ny - 1, -1, -1):
        row = "".join(".#o"[int(g[zlevel, x, y])] for x in range(nx))
        if set(row) == {"."}:
            continue
        print(f"y={y:3d} {row}")
elif mode == "xz":
    print(f"\n--- vertical slice, y = {sliceloc} m   (row = z, col = x) ---")
    print("     " + "".join(str(x // 10 % 10) for x in range(nx)))
    print("     " + "".join(str(x % 10) for x in range(nx)))
    for z in range(nz - 1, -1, -1):
        print(f"z={z:3d} " + "".join(".#o"[int(g[z, x, sliceloc])] for x in range(nx)))
elif mode == "yz":
    print(f"\n--- vertical slice, x = {sliceloc} m   (row = z, col = y) ---")
    print("     " + "".join(str(y // 10 % 10) for y in range(ny)))
    print("     " + "".join(str(y % 10) for y in range(ny)))
    for z in range(nz - 1, -1, -1):
        line = "".join(".#o"[int(g[z, sliceloc, y])] for y in range(ny))
        print(f"z={z:3d} " + line)
