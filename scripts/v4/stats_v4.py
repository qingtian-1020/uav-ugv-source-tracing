#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
stats_v4.py -- statistics of the finished v4 run (south-east wind).

Prints what the design note and the deliverable README quote:
  * whole-field time series (peak, cells > 0.1 / 10 ppm, total mass)
  * detector-level values along the advected plume path
  * the footprint of the 0.1 ppm isosurface at the last frame

Axis order: GADEN's result vector is x-fastest, so reshape(NZ,NY,NX) and index
[k, j, i].  (The WIND csv is the opposite, z-fastest; mixing the two turns a
plume into a diamond scatter - see the note in wind_stats_v4.py.)
"""
import os
import struct
import zlib

import numpy as np

NX, NY, NZ = 120, 80, 30
X0, Y0 = -50.0, -40.0
RES = ("/home/cdb/uav_dog_plume/gaden_projects/plant_v4/"
       "environment_configurations/config1/simulations/sim_v4_nh3/result")

files = sorted(os.listdir(RES), key=lambda s: int(s.split("_")[1]))
NC = NX * NY * NZ


def decode(path):
    raw = open(path, "rb").read()
    mode = raw[13]
    buf = zlib.decompress(raw[22:]) if mode == 1 else raw[22:]
    off = len(buf) - NC * 4 - 8
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)


A = np.stack([decode(os.path.join(RES, f)) for f in files])
T = len(files)
t = np.arange(T) * 2.0
print("snapshots %d, t = 0 .. %.0f s" % (T, t[-1]))

print("\n--- whole field ---")
print("   t     peak   >0.1ppm  >10ppm   sum(ppm*m3)")
for k in list(range(0, T, 10)) + [T - 1]:
    a = A[k]
    print("  %3.0f s  %7.1f   %6d   %6d   %10.1f"
          % (t[k], a.max(), (a > 0.1).sum(), (a > 10).sum(), a.sum()))

print("\n--- detector layer z = 0.5 m (dog nose), along the advected path ---")
# the streamline leaves the source heading west-north-west, so sample a grid of
# points rather than a single line
pts = [(22.0, -19.5), (16.0, -16.0), (10.0, -14.0), (4.0, -13.0),
       (-2.0, -12.5), (-8.0, -12.2), (-16.0, -12.0), (-24.0, -12.2),
       (-32.0, -13.0), (-40.0, -14.5), (-46.0, -17.0)]
print("  point            first>0.1   mean(t>60)   min      max     peak/mean")
for (x, y) in pts:
    i = int(x - X0)
    j = int(y - Y0)
    s = A[:, 0, j, i]
    s2 = s[t >= 60]
    first = t[np.argmax(s > 0.1)] if (s > 0.1).any() else -1
    print("  (%6.1f,%6.1f)  %8.0f s  %8.2f  %7.2f  %7.2f   %5.2f"
          % (x, y, first, s2.mean(), s2.min(), s2.max(),
             s2.max() / max(s2.mean(), 1e-9)))

print("\n--- footprint of the 0.1 ppm isosurface, last frame ---")
a = A[-1]
print("  z-block   cells>0.1   peak   x-range of the plume   y-range")
for k in range(0, 12):
    L = a[k]
    m = L > 0.1
    if m.any():
        ii, jj = np.where(m)
        print("  z %2d-%2d    %6d    %8.1f   x %6.1f .. %6.1f   y %6.1f .. %6.1f"
              % (k, k + 1, m.sum(), L.max(), X0 + ii.min(), X0 + ii.max(),
                 Y0 + jj.min(), Y0 + jj.max()))
    else:
        print("  z %2d-%2d    %6d" % (k, k + 1, 0))

print("\n--- how much of the site is covered (last frame, z 0..2 m) ---")
site = a[0:2, 10:70, 0:100]          # x -50..50, y -30..30
print("  cells > 0.1 ppm inside the fence : %d  (%.1f%% of the layer)"
      % ((site > 0.1).sum(), 100.0 * (site > 0.1).mean()))
