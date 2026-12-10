#!/usr/bin/env python3
"""Print the bounding box and triangle count of every STL in a folder."""
import struct
import sys
import glob
import os


def read_stl(path):
    with open(path, "rb") as f:
        head = f.read(84)
        n = struct.unpack("<I", head[80:84])[0]
        size = os.path.getsize(path)
        if 84 + n * 50 == size:
            lo = [1e30] * 3
            hi = [-1e30] * 3
            for _ in range(n):
                rec = f.read(50)
                for k in range(3):
                    v = struct.unpack("<3f", rec[12 + k * 12: 24 + k * 12])
                    for i in range(3):
                        lo[i] = min(lo[i], v[i])
                        hi[i] = max(hi[i], v[i])
            return n, lo, hi
        # ascii
        f.seek(0)
        txt = f.read().decode("ascii", "ignore")
        n = txt.count("facet normal")
        lo = [1e30] * 3
        hi = [-1e30] * 3
        for line in txt.splitlines():
            p = line.split()
            if len(p) == 4 and p[0] == "vertex":
                for i in range(3):
                    lo[i] = min(lo[i], float(p[i + 1]))
                    hi[i] = max(hi[i], float(p[i + 1]))
        return n, lo, hi


folder = sys.argv[1] if len(sys.argv) > 1 else "."
for p in sorted(glob.glob(os.path.join(folder, "*.stl"))):
    n, lo, hi = read_stl(p)
    print(f"{os.path.basename(p):22s} tris={n:5d}  "
          f"x[{lo[0]:7.2f},{hi[0]:7.2f}] y[{lo[1]:7.2f},{hi[1]:7.2f}] z[{lo[2]:7.2f},{hi[2]:7.2f}]")
