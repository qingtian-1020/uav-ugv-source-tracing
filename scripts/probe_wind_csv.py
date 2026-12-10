#!/usr/bin/env python3
"""Sample the 1 m GADEN wind CSV at arbitrary points.

This is the cheapest way to answer "where does the gas actually go?" without
starting Gazebo: the CSV is exactly what GADEN advects filaments through, so the
velocity at a sequence of points traces the path a filament will take.

Usage:
    probe_wind_csv.py <csv> x1,y1,z1 x2,y2,z2 ...

The CSV must be the one written by cellcentres_to_gaden_csv.py, i.e.
    Points:0,Points:1,Points:2,U:0,U:1,U:2
    x,y,z,u,v,w   (one row per cell centre, 1 m spacing, row-major x then y then z)
"""
import math
import sys

import numpy as np


def load(path):
    with open(path) as f:
        first = f.readline()
        if "Points" not in first:
            sys.exit("unexpected header %r - GADEN will read the columns "
                     "swapped; regenerate with cellcentres_to_gaden_csv.py" % first)
    return np.loadtxt(path, delimiter=",", skiprows=1)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    data = load(sys.argv[1])
    xyz = data[:, :3]
    uvw = data[:, 3:6]

    # rebuild the regular grid so lookups are O(1)
    xs = np.unique(np.round(xyz[:, 0], 6))
    ys = np.unique(np.round(xyz[:, 1], 6))
    zs = np.unique(np.round(xyz[:, 2], 6))
    nx, ny, nz = len(xs), len(ys), len(zs)
    print(f"grid {nx} x {ny} x {nz} = {nx*ny*nz} points "
          f"({data.shape[0]} rows), "
          f"x {xs[0]:.1f}..{xs[-1]:.1f}  y {ys[0]:.1f}..{ys[-1]:.1f}  z {zs[0]:.1f}..{zs[-1]:.1f}")

    grid = np.full((nx, ny, nz, 3), np.nan)
    ix = np.searchsorted(xs, np.round(xyz[:, 0], 6))
    iy = np.searchsorted(ys, np.round(xyz[:, 1], 6))
    iz = np.searchsorted(zs, np.round(xyz[:, 2], 6))
    grid[ix, iy, iz] = uvw

    print(f"\n{'x':>6s} {'y':>6s} {'z':>6s} {'u':>7s} {'v':>7s} {'w':>7s} "
          f"{'|U|':>6s} {'dir':>6s}")
    print("-" * 62)
    for spec in sys.argv[2:]:
        try:
            x, y, z = (float(t) for t in spec.split(","))
        except ValueError:
            sys.exit(f"bad point {spec!r}, want x,y,z")
        i = int(np.searchsorted(xs, x) - (x < xs[-1]))
        j = int(np.searchsorted(ys, y) - (y < ys[-1]))
        k = int(np.searchsorted(zs, z) - (z < zs[-1]))
        i = min(max(i, 0), nx - 1)
        j = min(max(j, 0), ny - 1)
        k = min(max(k, 0), nz - 1)
        u, v, w = grid[i, j, k]
        spd = math.sqrt(u * u + v * v + w * w)
        d = (math.degrees(math.atan2(v, u)) + 360.0) % 360.0 if spd > 1e-9 else float("nan")
        print(f"{xs[i]:6.2f} {ys[j]:6.2f} {zs[k]:6.2f} {u:7.3f} {v:7.3f} {w:7.3f} "
              f"{spd:6.2f} {d:6.1f}")


if __name__ == "__main__":
    main()
