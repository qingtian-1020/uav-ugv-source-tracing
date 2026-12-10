#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
trace_v4.py -- integrate a streamline through the CFD wind field from the
release point, so the expected plume path can be checked before GADEN runs.

A filament in GADEN is advected by exactly this field (no wall blocking at the
filament level: the obstacles are already inside the field as solid cells), so
a streamline here is a good predictor of the plume centreline - and of where
it turns when the 2 m road walls channel the 45 deg inflow.

Stop conditions: leaving the site box, or entering a solid cell (there the
field value is the backfilled neighbour, so continuing would be fiction).
"""
import math
import numpy as np

CSV = "/home/cdb/uav_dog_plume/cfd/wind_v4_at_cell_centers.csv"
OCC = "/home/cdb/uav_dog_plume/gaden_projects/plant_v4/environment_configurations/config1/OccupancyGrid3D.csv"
NX, NY, NZ = 120, 80, 30
X0, Y0, Z0 = -50.0, -40.0, 0.0

d = np.loadtxt(CSV, delimiter=",", skiprows=1)
V = d[:, 3:6].reshape(NX, NY, NZ, 3)


def occ_grid():
    """cell_state[x][y][z] with 0 free, 1 occupied, 2 outlet."""
    lines = open(OCC).read().split("\n")
    g = np.zeros((NX, NY, NZ), dtype=np.int8)
    x = y = z = 0
    for ln in lines[4:]:
        ln = ln.strip()
        if not ln:
            continue
        if ln == ";":
            z += 1
            x = y = 0
            continue
        for tok in ln.split():
            g[x, y, z] = int(tok)
            y += 1
        x += 1
        y = 0
    return g


G = occ_grid()


def ij(x, y):
    return int(math.floor(x - X0)), int(math.floor(y - Y0))


def sample(x, y, k):
    i, j = ij(x, y)
    i = min(max(i, 0), NX - 1)
    j = min(max(j, 0), NY - 1)
    return V[i, j, min(max(k, 0), NZ - 1)]


def trace(x, y, z, tmax=90.0, dt=0.5):
    k = int(z)
    px, py = x, y
    t = 0.0
    out = [(t, px, py)]
    while t < tmax:
        i, j = ij(px, py)
        if not (0 <= i < NX and 0 <= j < NY):
            break
        if G[i, j, k] != 0:
            out.append((t, px, py, "SOLID"))
            break
        u, v, w = sample(px, py, k)
        sp = math.hypot(u, v)
        if sp < 0.05:
            out.append((t, px, py, "STAGNANT"))
            break
        px += u * dt
        py += v * dt
        t += dt
        if t % 5.0 < dt / 2:
            out.append((t, px, py))
    return out, t


print("streamline from the release point (22.0, -19.5), z = 0.5 m\n")
for z in (0.5, 1.5, 3.5):
    tr, tt = trace(22.0, -19.5, z)
    print("z = %.1f m :  %d points, %.0f s" % (z, len(tr), tt))
    for i, p in enumerate(tr):
        if i % 2 == 0 or i == len(tr) - 1:
            tag = p[3] if len(p) > 3 else ""
            print("   t=%5.1f s  (%6.1f, %6.1f) %s" % (p[0], p[1], p[2], tag))
    print()

# where does the field actually push a parcel in the first 20 s?
u, v, w = sample(22.0, -19.5, 0)
print("local vector at the source : U=(%+.2f,%+.2f,%+.2f)  |U|=%.2f  from %.0f deg"
      % (u, v, w, math.hypot(u, v), math.degrees(math.atan2(-u, -v)) % 360))
