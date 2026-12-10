#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wind_stats_v4.py -- sanity check of the CFD wind field handed to GADEN.

Reads cfd/wind_v4_at_cell_centers.csv and reports the vertical profile, the
agreement with the intended meteorological 135 deg (a SOUTH-EAST wind, i.e.
flow direction (-1,+1,0), blowing towards the north-west), and the point
values quoted in the design note.

ROW ORDER MATTERS.  wind_to_gaden_csv.py writes rows in the order
    r = (ix*NY + iy)*NZ + iz
i.e. C-order of an (NX,NY,NZ) array, so Z VARIES FASTEST and X slowest.
GADEN itself does not care - Preprocessing.cpp assigns each line with
env.coordsToIndices(point), so only the per-line (position, velocity) PAIRING
has to be right.  But any numpy reader here must reshape to (NX,NY,NZ,3) and
index [i,j,k].  Reshaping to (NZ,NY,NX) silently mixes z into x and turns a
clean log profile into a flat 4.5 m/s field.
"""
import numpy as np

CSV = "/home/cdb/uav_dog_plume/cfd/wind_v4_at_cell_centers.csv"
NX, NY, NZ = 120, 80, 30
X0, Y0 = -50.0, -40.0
TARGET = 135.0                     # meteorological direction the wind comes FROM

d = np.loadtxt(CSV, delimiter=",", skiprows=1)
print("rows %d  (expect %d x %d x %d = %d)" % (len(d), NX, NY, NZ, NX * NY * NZ))
assert len(d) == NX * NY * NZ
V = d[:, 3:6].reshape(NX, NY, NZ, 3)          # [i, j, k]  <- z fastest


def cell(x, y, z):
    return int(np.floor(x - X0)), int(np.floor(y - Y0)), int(np.floor(z))


def q(x, y, z, label=""):
    i, j, k = cell(x, y, z)
    u, v, w = V[i, j, k]
    sp = float(np.hypot(u, v))
    frm = float(np.degrees(np.arctan2(-u, -v)) % 360.0)
    dev = abs(((frm - TARGET + 180.0) % 360.0) - 180.0)
    print("%-34s cell(%3d,%3d,%2d) z %d-%d m  U=(%+.2f,%+.2f,%+.2f)  "
          "|U|=%.2f  from %5.1f deg  (dev %4.1f)"
          % (label, i, j, k, k, k + 1, u, v, w, sp, frm, dev))


print("\nlayer   |U| p10  p50  p90   dir p50   within +-15 deg of 135   free")
for k in (0, 1, 2, 5, 10, 20):
    S = V[:, :, k]
    sp = np.hypot(S[..., 0], S[..., 1])
    frm = np.degrees(np.arctan2(-S[..., 0], -S[..., 1])) % 360.0
    m = sp > 1.0
    dd = frm[m]
    dev = np.abs(((dd - TARGET + 180.0) % 360.0) - 180.0)
    print("z %2d-%2d m  %5.2f  %5.2f  %5.2f   %6.1f    %5.1f%%   (free %.1f%%)"
          % (k, k + 1, np.percentile(sp[m], 10), np.median(sp[m]),
             np.percentile(sp[m], 90), np.median(dd),
             100.0 * (dev < 15).mean(), 100.0 * m.mean()))

print("\n--- rejected site: building_B south wall foot (kept for the record) ---")
q(12.0, 6.5, 0.4, "  OLD wall foot, z0.4 (dog)")
q(12.0, 6.5, 1.4, "  OLD wall foot, z1.4")
q(9.6, 6.0, 0.4, "  OLD, bldg_B SW corner")

print("\n--- chosen site: storage_tank_1 north flank, and its wake ---")
q(22.0, -19.5, 0.6, "  SOURCE (22,-19.5,0.6)")
q(22.0, -21.0, 0.6, "  tank shell itself (y=-21)")
q(22.0, -23.0, 0.6, "  tank axis (inside)")
q(23.4, -24.4, 0.6, "  tank SE face (upwind side)")
q(20.6, -21.6, 0.6, "  tank wake, 2 m downwind")
q(18.5, -19.5, 0.6, "  tank wake, 5 m downwind")

print("\n--- along the plume axis, s = distance north-west of the source ---")
import math
for s in (0, 3, 6, 10, 15, 20, 25, 30, 35, 40, 45):
    x = 22.0 - s / math.sqrt(2.0)
    y = -19.5 + s / math.sqrt(2.0)
    q(x, y, 0.6, "  s=%2d m  (%5.1f,%5.1f) z0.6" % (s, x, y))
q(11.4, -8.9, 3.5, "  s=15, z3.5 (drone)")
q(-6.3, 8.8, 0.6, "  s=40, inside the A/B corridor")
q(-6.3, 8.8, 3.5, "  s=40, z3.5 (drone)")
q(30.0, -30.0, 0.6, "  open yard reference (SE corner)")
