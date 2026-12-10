#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wind_to_gaden_csv.py  --  CFD cell centres -> GADEN wind CSV, for a grid that
does NOT start at the origin.

scripts/cellcentres_to_gaden_csv.py assumes [0,xmax]x[0,ymax]x[0,zmax].
chemical_plant_v4.world has its origin at the centre of the site, so the GADEN
environment starts at x = -50, y = -40.  This wrapper reuses that module's
OpenFOAM ASCII reader and only changes the bin origin.

Output: columns x,y,z,u,v,w on a 1 m grid over
        [xmin,xmax] x [ymin,ymax] x [0,zmax], volume-weighted per bin,
        empty bins backfilled from the nearest CFD cell.
"""
import argparse
import importlib.util
import os
import sys

import numpy as np

ORIG = os.path.expanduser("~/uav_dog_plume/scripts/cellcentres_to_gaden_csv.py")
spec = importlib.util.spec_from_file_location("cc2g", ORIG)
cc2g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cc2g)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True)
    ap.add_argument("--time", default="latest")
    ap.add_argument("--dx", type=float, default=1.0)
    ap.add_argument("--xmin", type=float, required=True)
    ap.add_argument("--xmax", type=float, required=True)
    ap.add_argument("--ymin", type=float, required=True)
    ap.add_argument("--ymax", type=float, required=True)
    ap.add_argument("--zmax", type=float, default=30.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    tdir, tpath = cc2g.read_time_dir(args.case, args.time)
    print("reading time directory %s" % tdir)

    nC, C = cc2g._read_list(os.path.join(tpath, "C"))
    nU, U = cc2g._read_list(os.path.join(tpath, "U"))
    C = C.reshape(-1, 3)
    U = U.reshape(-1, 3)
    if C.shape[0] != nC or U.shape[0] != nC:
        sys.exit("cell count mismatch: C %d U %d header %d"
                 % (C.shape[0], U.shape[0], nC))

    vp = os.path.join(tpath, "Vc")
    if not os.path.exists(vp):
        vp = os.path.join(tpath, "V")
    if os.path.exists(vp):
        _, V = cc2g._read_list(vp)
        V = V.reshape(-1)
        if V.size != nC:
            sys.exit("volume field size %d != %d" % (V.size, nC))
    else:
        V = np.ones(nC)

    dx = args.dx
    nx = int(round((args.xmax - args.xmin) / dx))
    ny = int(round((args.ymax - args.ymin) / dx))
    nz = int(round(args.zmax / dx))

    ix = np.floor((C[:, 0] - args.xmin) / dx).astype(np.int64)
    iy = np.floor((C[:, 1] - args.ymin) / dx).astype(np.int64)
    iz = np.floor(C[:, 2] / dx).astype(np.int64)
    ok = ((ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny) & (iz >= 0) & (iz < nz))
    print("cells=%d  inside grid=%d (%.1f%%)" % (nC, ok.sum(), 100.0 * ok.sum() / nC))

    idx = (ix[ok] * ny + iy[ok]) * nz + iz[ok]
    nbin = nx * ny * nz
    w = V[ok]
    wsum = np.bincount(idx, weights=w, minlength=nbin)
    usum = np.bincount(idx, weights=U[ok, 0] * w, minlength=nbin)
    vsum = np.bincount(idx, weights=U[ok, 1] * w, minlength=nbin)
    zsum = np.bincount(idx, weights=U[ok, 2] * w, minlength=nbin)

    filled = wsum > 0
    u = np.zeros(nbin)
    v = np.zeros(nbin)
    ww = np.zeros(nbin)
    u[filled] = usum[filled] / wsum[filled]
    v[filled] = vsum[filled] / wsum[filled]
    ww[filled] = zsum[filled] / wsum[filled]

    from scipy.spatial import cKDTree
    gx, gy, gz = np.meshgrid(args.xmin + (np.arange(nx) + 0.5) * dx,
                             args.ymin + (np.arange(ny) + 0.5) * dx,
                             (np.arange(nz) + 0.5) * dx,
                             indexing="ij")
    gpts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
    empty = ~filled
    if empty.any():
        tree = cKDTree(C[ok])
        dist, near = tree.query(gpts[empty], k=1, workers=-1)
        u[empty] = U[ok][near, 0]
        v[empty] = U[ok][near, 1]
        ww[empty] = U[ok][near, 2]
        print("backfilled %d bins (max d = %.2f m)" % (int(empty.sum()), dist.max()))

    data = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel(), u, v, ww])
    # First token of the header must be "Points": gaden_core sniffs only that
    # and otherwise reads (u,v,w,px,py,pz) i.e. position and velocity swapped.
    np.savetxt(args.out, data, fmt="%.6f", delimiter=",",
               header="Points:0,Points:1,Points:2,U:0,U:1,U:2", comments="")

    sp = np.sqrt(u ** 2 + v ** 2 + ww ** 2)
    print("wrote %s  (%d = %dx%dx%d @ %.2g m)" % (args.out, nbin, nx, ny, nz, dx))
    print("  speed %.3f .. %.3f m/s (mean %.3f)"
          % (sp.min(), sp.max(), sp.mean()))
    print("  file  %.1f MB" % (os.path.getsize(args.out) / 1e6))


if __name__ == "__main__":
    main()
