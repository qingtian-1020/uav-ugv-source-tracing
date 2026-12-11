#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_wind_csv.py - sanity check the GADEN wind CSV at physically meaningful points."""
import os
import sys
import numpy as np

# 默认查 v4 的风场（100x80）。v8 用 -- 参数传 cfd/wind_v8_at_cell_centers.csv。
# 旧的无场景后缀 wind_at_cell_centers.csv 已从仓库移除：它只服务早已失效的
# plant_100m 链路（cfd/site_100m 不存在），留着 16 MB 没人读。
PATH = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "cfd", "wind_v4_at_cell_centers.csv")

POINTS = [
    # label,                       x,    y,   z
    ("SW corner inflow  z=0.5",    1.0,  1.0,  0.5),
    ("SW corner inflow  z=10",     1.0,  1.0, 10.0),
    ("open yard S of shop",       55.0,  5.0,  2.0),
    ("INSIDE shop (source 1)",    20.0, 25.0,  1.0),
    ("INSIDE shop  near S door",  19.0, 13.0,  2.0),
    ("south door opening",        19.0, 10.5,  2.0),
    ("just outside S door",       19.0,  8.0,  2.0),
    ("open yard mid",             55.0, 50.0,  2.0),
    ("upwind of tank T1",         72.0, 50.0,  4.0),
    ("tank T1 top (source 2)",    80.0, 50.0, 13.0),
    ("lee of tank T1 (NE)",       86.0, 56.0,  4.0),
    ("lee of shop (NE)",          56.0, 46.0,  6.0),
    ("NE far field z=10",         95.0, 95.0, 10.0),
    ("above site  z=25",          50.0, 50.0, 25.0),
]

print("loading %s ..." % PATH)
raw = np.loadtxt(PATH, delimiter=",", skiprows=1)
print("rows = %d" % len(raw))

gx = np.round(raw[:, 0] - 0.5).astype(int)
gy = np.round(raw[:, 1] - 0.5).astype(int)
gz = np.round(raw[:, 2] - 0.5).astype(int)
nx, ny, nz = gx.max() + 1, gy.max() + 1, gz.max() + 1
print("grid = %d x %d x %d" % (nx, ny, nz))

U = np.zeros((nx, ny, nz, 3))
U[gx, gy, gz] = raw[:, 3:6]


def at(x, y, z):
    i = min(max(int(np.floor(x)), 0), nx - 1)
    j = min(max(int(np.floor(y)), 0), ny - 1)
    k = min(max(int(np.floor(z)), 0), nz - 1)
    return U[i, j, k]


print()
print("%-26s %-18s %8s %8s %8s %8s %7s" %
      ("point", "(x,y,z)", "u", "v", "w", "|U|", "dir"))
print("-" * 88)
for label, x, y, z in POINTS:
    u, v, w = at(x, y, z)
    sp = float(np.hypot(np.hypot(u, v), w))
    d = np.degrees(np.arctan2(v, u))
    print("%-26s (%5.1f,%5.1f,%5.1f) %8.3f %8.3f %8.3f %8.3f %6.1f deg"
          % (label, x, y, z, u, v, w, sp, d))

print()
print("=== speed statistics over the whole grid ===")
sp3 = np.sqrt((U ** 2).sum(axis=3))
print("  min %.4f  max %.3f  mean %.3f  median %.3f m/s"
      % (sp3.min(), sp3.max(), sp3.mean(), np.median(sp3)))
print("  cells below 0.2 m/s : %d (%.1f%%)"
      % ((sp3 < 0.2).sum(), 100.0 * (sp3 < 0.2).sum() / sp3.size))
print("  negative-w (sinking) : %d (%.1f%%)"
      % ((U[:, :, :, 2] < -0.05).sum(), 100.0 * (U[:, :, :, 2] < -0.05).sum() / sp3.size))

print()
print("=== vertical profile at SW corner (1,1) ===")
for k in [0, 1, 2, 4, 9, 14, 19, 24, 29]:
    u, v, w = U[1, 1, k]
    print("  z=%5.1f  U=(%7.3f,%7.3f,%7.3f)  |U|=%6.3f"
          % (k + 0.5, u, v, w, np.hypot(np.hypot(u, v), w)))
