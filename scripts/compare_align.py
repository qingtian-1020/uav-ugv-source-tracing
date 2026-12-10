#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
compare_align.py -- did voxel-centring change the PLUME, or only the cell value
at the source?

Reads <sim>/result          (post-alignment)
  and <sim>/result_prealign (pre-alignment; same seed, same params)
and reports, over the statistically steady window (default iteration 20..87):

  peak ppm        max over the domain
  >0.1 ppm cells  plume extent
  >1 ppm cells    core
  src ppm         value in the source cell (what a probe standing there reads)
  sum kppm        integral of concentration: mass must be conserved
  bbox            where the >0.1 ppm cloud reaches

Usage:  python3 compare_align.py [min_iter] [max_iter]
"""
import glob
import os
import struct
import sys
import zlib

import numpy as np

PROJ = os.path.expanduser("~/uav_dog_plume/gaden_projects")
GRIDS = {  # proj -> minCoord (cellSize is 1 m everywhere)
    "plant_v4": (-50.0, -40.0, 0.0),
    "plant_100m_v8": (0.0, 0.0, 0.0),
}


def grid(proj):
    cfg = sorted(glob.glob(os.path.join(PROJ, proj, "environment_configurations", "config*")))[0]
    hdr = {}
    with open(os.path.join(cfg, "OccupancyGrid3D.csv")) as f:
        for _ in range(4):
            ln = f.readline()
            hdr[ln.split()[0].lstrip("#")] = ln.split()[1:]
    nx, ny, nz = (int(v) for v in hdr["num_cells"])
    return cfg, nx, ny, nz


def decode(path, nx, ny, nz):
    ncell = nx * ny * nz
    raw = open(path, "rb").read()
    mode = raw[13]
    buf = zlib.decompress(raw[22:]) if mode == 1 else raw[22:]
    off = len(buf) - ncell * 4 - 8
    if struct.unpack("<Q", buf[off:off + 8])[0] != ncell:
        raise ValueError("grid mismatch in %s" % path)
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(nz, ny, nx)


def source_of(sim_yaml):
    for ln in open(sim_yaml):
        if ln.strip().startswith("position:"):
            return tuple(float(v) for v in ln.split("[")[1].split("]")[0].split(","))
    return None


def stats(d, i0, i1, nx, ny, nz, x0, y0, z0, src_idx):
    pk, n01, n1, src, tot = [], [], [], [], []
    bx = [[] for _ in range(6)]
    for it in range(i0, i1 + 1):
        p = os.path.join(d, "iteration_%d" % it)
        if not os.path.exists(p):
            continue
        a = decode(p, nx, ny, nz)
        pk.append(float(a.max()))
        m = a > 0.1
        n01.append(int(m.sum()))
        n1.append(int((a > 1.0).sum()))
        tot.append(float(a.sum()) / 1e3)
        if m.any():
            k, j, i = np.nonzero(m)
            bx[0].append(x0 + i.min()); bx[1].append(x0 + i.max() + 1)
            bx[2].append(y0 + j.min()); bx[3].append(y0 + j.max() + 1)
            bx[4].append(z0 + k.min()); bx[5].append(z0 + k.max() + 1)
        if src_idx:
            ii, jj, kk = src_idx
            if 0 <= ii < nx and 0 <= jj < ny and 0 <= kk < nz:
                src.append(float(a[kk, jj, ii]))
    if not pk:
        return None
    mean = lambda v: "%.0f+-%.0f" % (np.mean(v), np.std(v))
    return ("%.0f+-%.0f" % (np.mean(pk), np.std(pk)), mean(n01), mean(n1),
            "%.0f+-%.0f" % (np.mean(src), np.std(src)) if src else "-",
            "%.1f+-%.1f" % (np.mean(tot), np.std(tot)),
            "x[%.0f,%.0f] y[%.0f,%.0f] z[%.0f,%.0f]"
            % (min(bx[0]), max(bx[1]), min(bx[2]), max(bx[3]), min(bx[4]), max(bx[5])))


def main():
    i0 = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    i1 = int(sys.argv[2]) if len(sys.argv) > 2 else 87
    for proj in ("plant_v4", "plant_100m_v8"):
        cfg, nx, ny, nz = grid(proj)
        x0, y0, z0 = GRIDS[proj]
        print("=" * 112)
        print("%s  %dx%dx%d  min(%.0f,%.0f,%.0f)  window %d..%d"
              % (proj, nx, ny, nz, x0, y0, z0, i0, i1))
        for sim in sorted(glob.glob(os.path.join(cfg, "simulations", "*"))):
            sy = os.path.join(sim, "sim.yaml")
            if not os.path.exists(sy):
                continue
            pos = source_of(sy)
            src_idx = (int((pos[0] - x0) // 1), int((pos[1] - y0) // 1), int((pos[2] - z0) // 1))
            print("  %-12s src %s -> voxel %s" % (os.path.basename(sim), pos, src_idx))
            print("    %-5s %-13s %-15s %-13s %-12s %-13s %s"
                  % ("run", "peak ppm", ">0.1 cells", ">1 cells", "src ppm", "sum kppm", "bbox of >0.1 ppm"))
            for tag, sub in (("pre", "result_prealign"), ("post", "result")):
                d = os.path.join(sim, sub)
                if not os.path.isdir(d):
                    continue
                r = stats(d, i0, i1, nx, ny, nz, x0, y0, z0, src_idx)
                if r:
                    print("    %-5s %-13s %-15s %-13s %-12s %-13s %s" % ((tag,) + r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
