#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
align_source_voxel.py -- does every declared gas-source position sit on the
CENTRE of the voxel it actually releases into?

GADEN 3.0 facts this script encodes (from gaden_core/src/Environment.cpp):
  coordsToIndices(p) = (p - minCoord) / cellSize      -> glm::ivec3
  glm vec3 -> ivec3 is a static_cast, i.e. TRUNCATION toward zero, not floor,
  not round. Inside the domain (p - minCoord >= 0) trunc == floor.
  coordsOfCellCenter(i) = minCoord + (i + 0.5) * cellSize

PointSource::Emit() returns sourcePosition verbatim (no jitter), so the source
kernel is born at the exact float you typed, while the concentration you can
read back is the value of the voxel that contains it. If the declared point is
not on the voxel centre the kernel is born on (or near) a cell face: the peak
gets split between two cells, the cell you sample under-reports, and a point
that lands exactly on a face (delta == integer) is one ULP away from the
neighbour cell.

Read-only: prints a table plus the voxel-aligned position to paste into
sim.yaml. Nothing is modified.

Usage
  python3 align_source_voxel.py                 # both projects
  python3 align_source_voxel.py plant_v4
"""
import glob
import os
import struct
import sys
import zlib

import numpy as np

BASE = "/home/cdb/uav_dog_plume/gaden_projects"


def grid_header(cfg):
    path = os.path.join(cfg, "OccupancyGrid3D.csv")
    hdr = {}
    with open(path) as f:
        for _ in range(4):
            ln = f.readline()
            key = ln.split()[0].lstrip("#")
            hdr[key] = ln.split()[1:]
    nx, ny, nz = (int(v) for v in hdr["num_cells"])
    cell = float(hdr["cell_size(m)"][0])
    mn = [float(v) for v in hdr["env_min(m)"]]
    return (nx, ny, nz), cell, mn


def read_occupancy(cfg, shape):
    nx, ny, nz = shape
    path = os.path.join(cfg, "OccupancyGrid3D.csv")
    cells = np.full((nx, ny, nz), -1, dtype=np.int8)
    x = y = z = 0
    with open(path) as f:
        for _ in range(4):
            f.readline()
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            if ln == ";":
                z += 1
                x = 0
                y = 0
                continue
            if nz <= z:
                break
            row = [int(t) for t in ln.split()]
            cells[x, :len(row), z] = row[:ny]
            x += 1
            y = 0
    return cells


def last_iteration(sim_dir):
    res = os.path.join(sim_dir, "result")
    if not os.path.isdir(res):
        return None
    files = [f for f in os.listdir(res) if f.startswith("iteration_")]
    if not files:
        return None
    files.sort(key=lambda s: int(s.split("_")[1]))
    return os.path.join(res, files[-1])


def decode_result(path, shape):
    nx, ny, nz = shape
    ncell = nx * ny * nz
    raw = open(path, "rb").read()
    if raw[:12] != b"GADEN_RESULT":
        raise ValueError("not a GADEN 3.0 result file: %s" % path)
    mode = raw[13]
    usize = struct.unpack("<Q", raw[14:22])[0]
    if mode == 1:
        buf = zlib.decompress(raw[22:])
    elif mode == 0:
        buf = raw[22:]
    else:
        raise ValueError("compression mode %d" % mode)
    if len(buf) != usize:
        raise ValueError("size mismatch %d != %d" % (len(buf), usize))
    off = len(buf) - ncell * 4 - 8
    if struct.unpack("<Q", buf[off:off + 8])[0] != ncell:
        raise ValueError("vector length mismatch")
    arr = np.frombuffer(buf[off + 8:], dtype="<f4")
    return arr.reshape(nz, ny, nx)


def parse_yaml(path):
    pos = None
    gas = None
    keep = {}
    with open(path) as f:
        for ln in f:
            s = ln.strip()
            if s.startswith("position:"):
                body = s.split("[", 1)[1].split("]", 1)[0]
                pos = tuple(float(v) for v in body.split(","))
            elif s.startswith("gasType:"):
                gas = int(s.split(":", 1)[1])
            for k in ("filamentPPMcenter", "filamentInitialSigma", "numFilaments_sec"):
                if s.startswith(k + ":"):
                    keep[k] = s.split(":", 1)[1].strip()
    return pos, gas, keep


def to_idx(p, mn, cell):
    # GADEN: glm::ivec3( (p - mn) / cell ) == trunc toward zero
    return tuple(int((p[i] - mn[i]) / cell) for i in range(3))


def main():
    want = sys.argv[1] if len(sys.argv) > 1 else None
    projects = [want] if want else sorted(os.listdir(BASE))
    state = {0: "Free", 1: "Occupied", 2: "Outlet", 3: "Uninit"}

    for proj in projects:
        pdir = os.path.join(BASE, proj)
        if not os.path.isdir(pdir):
            continue
        cfgs = sorted(glob.glob(os.path.join(pdir, "environment_configurations", "config*")))
        for cfg in cfgs:
            if not os.path.exists(os.path.join(cfg, "OccupancyGrid3D.csv")):
                continue
            shape, cell, mn = grid_header(cfg)
            occ = read_occupancy(cfg, shape)
            nx, ny, nz = shape
            print("=" * 78)
            print("%s  grid %dx%dx%d @%.3g m  min (%.4g, %.4g, %.4g)  max (%.4g, %.4g, %.4g)"
                  % (proj + "/" + os.path.basename(cfg), nx, ny, nz, cell,
                     mn[0], mn[1], mn[2],
                     mn[0] + nx * cell, mn[1] + ny * cell, mn[2] + nz * cell))
            sims = sorted(glob.glob(os.path.join(cfg, "simulations", "*", "sim.yaml")))
            for sy in sims:
                sim = os.path.basename(os.path.dirname(sy))
                pos, gas, keep = parse_yaml(sy)
                if pos is None:
                    print("  %-14s no position" % sim)
                    continue
                idx = to_idx(pos, mn, cell)
                ctr = tuple(mn[i] + (idx[i] + 0.5) * cell for i in range(3))
                d = tuple(pos[i] - ctr[i] for i in range(3))
                norm = float(np.linalg.norm(d))
                st = int(occ[idx]) if all(0 <= idx[i] < shape[i] for i in range(3)) else -1
                aligned = tuple(round(v, 3) for v in ctr)
                print("\n  %-14s gasType=%s  %s" % (sim, gas, " ".join(
                    "%s=%s" % (k, v) for k, v in keep.items())))
                print("    declared   (%7.3f, %7.3f, %7.3f)" % pos)
                print("    voxel idx  (%3d, %3d, %2d)" % idx)
                print("    voxel ctr  (%7.3f, %7.3f, %7.3f)" % ctr)
                print("    offset     (%+6.3f, %+6.3f, %+6.3f)  |d| = %.3f m%s"
                      % (d[0], d[1], d[2], norm,
                         "   <-- ON A CELL FACE" if norm > 0.6 * cell else
                         ("   <-- centred" if norm < 0.02 * cell else "")))
                print("    state      %s" % state.get(st, "OutOfBounds"))
                print("    aligned    %s   %s" % (aligned,
                      "" if st == 0 else "<-- NOT FREE, do not use"))

                it = last_iteration(os.path.dirname(sy))
                if it is None:
                    continue
                arr = decode_result(it, shape)
                i, j, k = idx
                if not (0 <= i < nx and 0 <= j < ny and 0 <= k < nz):
                    continue
                v_src = float(arr[k, j, i])
                i0, i1 = max(0, i - 2), min(nx, i + 3)
                j0, j1 = max(0, j - 2), min(ny, j + 3)
                k0, k1 = max(0, k - 1), min(nz, k + 2)
                win = arr[k0:k1, j0:j1, i0:i1]
                pk = np.unravel_index(int(np.argmax(win)), win.shape)
                pk_idx = (i0 + pk[2], j0 + pk[1], k0 + pk[0])
                pk_ctr = tuple(mn[t] + (pk_idx[t] + 0.5) * cell for t in range(3))
                print("    %s: src cell %.2f ppm ; 5x5x3 peak %.2f ppm at idx %s ctr (%.1f, %.1f, %.1f)%s"
                      % (os.path.basename(it), v_src, float(win[pk]),
                         pk_idx, pk_ctr[0], pk_ctr[1], pk_ctr[2],
                         "   <-- peak NOT in source voxel" if pk_idx != idx else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
