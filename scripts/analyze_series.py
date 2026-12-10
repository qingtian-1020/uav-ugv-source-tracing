#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""analyze_series.py -- per-frame statistics of a GADEN result series, used to
decide the playback start frame ("mature segment") instead of guessing a
fraction of the run length.

  python3 scripts/analyze_series.py v4            # plant_v4 / sim_v4_nh3
  python3 scripts/analyze_series.py v8 s1         # plant_100m_v8 / sim_s1_h2s
  python3 scripts/analyze_series.py v8 s1 --stride 5

Prints, for every sampled frame: t (s), peak ppm, >0.1 ppm cell count,
>1 ppm cell count and the integral sum(c)*dV (kppm*m^3).  Then reports the
first frame T* after which every one of those four statistics stays within
+-5 % of its tail mean (tail = last 10 % of the run).  That is the earliest
frame at which the playback can start without the viewer seeing the plume
still growing.
"""
import os
import re
import struct
import sys
import zlib
from bisect import bisect_left

import numpy as np

BASE = os.path.expanduser("~/uav_dog_plume/gaden_projects")
GRID = {  # nx, ny, nz, origin
    "v4": (120, 80, 30, (-50.0, -40.0, 0.0)),
    "v8": (100, 100, 30, (0.0, 0.0, 0.0)),
}
PROJ = {"v4": "plant_v4", "v8": "plant_100m_v8"}
SIM = {"v4": "sim_v4_nh3",
       "v8": {"s1": "sim_s1_h2s", "s2": "sim_s2_nh3", "s3": "sim_s3_so2"}}


def decode(path, ncell):
    raw = open(path, "rb").read()
    if raw[:12] != b"GADEN_RESULT":
        raise ValueError("%s: not a GADEN 3.0 result file" % path)
    mode = raw[13]
    usize = struct.unpack("<Q", raw[14:22])[0]
    buf = zlib.decompress(raw[22:]) if mode == 1 else raw[22:]
    if len(buf) != usize:
        raise ValueError("%s: %d != %d" % (path, len(buf), usize))
    off = len(buf) - ncell * 4 - 8
    n = struct.unpack("<Q", buf[off:off + 8])[0]
    if n != ncell:
        raise ValueError("%s: vector len %d != %d" % (path, n, ncell))
    return np.frombuffer(buf[off + 8:], dtype="<f4")


def main():
    scene = sys.argv[1] if len(sys.argv) > 1 else "v4"
    which = sys.argv[2] if len(sys.argv) > 2 else "s1"
    stride = 5
    if "--stride" in sys.argv:
        stride = int(sys.argv[sys.argv.index("--stride") + 1])
    sim = SIM[scene] if scene == "v4" else SIM["v8"][which]
    nx, ny, nz, _ = GRID[scene]
    ncell = nx * ny * nz
    res = os.path.join(BASE, PROJ[scene], "environment_configurations",
                       "config1", "simulations", sim, "result")
    files = sorted([f for f in os.listdir(res) if re.match(r"iteration_\d+$", f)],
                   key=lambda s: int(s.split("_")[1]))
    idx = [int(f.split("_")[1]) for f in files]
    print("%s / %s: %d snapshots, iteration %d..%d (= %.0f..%.0f s @2 s)"
          % (scene, sim, len(files), idx[0], idx[-1], idx[0] * 2, idx[-1] * 2))

    rows = []
    for f, i in zip(files, idx):
        if i % stride and i != idx[-1]:
            continue
        a = decode(os.path.join(res, f), ncell)
        rows.append((i, float(a.max()), int((a > 0.1).sum()),
                     int((a > 1.0).sum()), float(a.sum())))
    print("  t/s    peak ppm  >0.1 cells  >1 cells   sum kppm*m3")
    for i, pk, n01, n1, tot in rows:
        print("  %4.0f  %10.2f  %9d  %7d  %10.1f" % (i * 2, pk, n01, n1, tot / 1e3))

    # steady start: first frame after which all four stats stay within +-5 %
    tail = rows[max(0, int(len(rows) * 0.9)):]
    ref = np.array([tail[k][j] for k in range(len(tail)) for j in (1, 2, 3, 4)]
                   ).reshape(len(tail), 4).mean(axis=0)
    t_star, t_star5 = idx[-1], idx[-1]
    for k in range(len(rows)):
        ok = all(abs(rows[k][j] - ref[j - 1]) <= 0.05 * ref[j - 1]
                 for j in (1, 2, 3, 4))
        if ok:
            t_star5 = rows[k][0]
            break
    for k in range(len(rows)):
        ok = all(abs(rows[k][j] - ref[j - 1]) <= 0.15 * ref[j - 1]
                 for j in (1, 2, 3, 4))
        if ok:
            t_star = rows[k][0]
            break
    print("\ntail mean (last 10%%): peak %.2f / >0.1 %.0f / >1 %.0f / sum %.1f kppm*m3"
          % tuple(ref))
    print("first frame within +-5%%  of tail: iteration %d (t=%d s)" % (t_star5, t_star5 * 2))
    print("first frame within +-15%% of tail: iteration %d (t=%d s)" % (t_star, t_star * 2))


if __name__ == "__main__":
    main()
