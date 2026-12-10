#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cellcentres_to_gaden_csv.py

Convert a converged OpenFOAM cell-centred velocity field into the regular wind
CSV that GADEN consumes:  columns  x,y,z,u,v,w   (metres, m/s), one header line.

Why cell centres and not a sampled plane: the internal lists of `C`, `U` and
`Vc` are index-aligned by cell, so no cell numbering map is needed.  (Sampling
a plane by face index is the classic source of a silent one-cell shift.)

Inputs (produced by scripts/_export_ascii.sh)
    <time>/C     cell centres     volVectorField   ASCII
    <time>/U     velocity         volVectorField   ASCII
    <time>/Vc    cell volumes     volScalarField   ASCII   (OpenFOAM-12 name;
                                                            older releases 'V')

Output: a structured cube on a dx-metre grid covering
[0,xmax] x [0,ymax] x [0,zmax], values volume-weighted per bin.
Bins that receive no CFD cell (inside buildings, above the sampled region)
are written as 0 0 0 and GADEN masks them as occupied.

Usage:
    python3 cellcentres_to_gaden_csv.py --time 2000 --dx 1 --zmax 30 \
        --out wind_at_cell_centers.csv
"""
import argparse
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
DEFAULT_CASE = os.path.join(PROJ, "cfd", "site_100m")


# --------------------------------------------------------------------------
# OpenFOAM ASCII field reader
# --------------------------------------------------------------------------
def _read_list(path):
    """Return (n, flat float64 array) for a nonuniform ASCII field."""
    if not os.path.exists(path):
        raise FileNotFoundError(path)
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        txt = f.read()

    i = txt.find("internalField")
    if i < 0:
        raise ValueError("%s: no internalField" % path)

    head = txt[i:i + 300]
    if "nonuniform" not in head:
        m = re.search(r"internalField\s+uniform\s+([^;]+);", txt[i:])
        if not m:
            raise ValueError("%s: cannot parse uniform field" % path)
        vals = re.findall(r"[-+0-9.eE]+", m.group(1))
        return 1, np.array([float(v) for v in vals], dtype=np.float64)

    j = txt.find("nonuniform", i)
    m = re.search(r"nonuniform\s+List<\w+>\s*(\d+)", txt[j:j + 300])
    if not m:
        raise ValueError("%s: cannot find list size" % path)
    n = int(m.group(1))

    k = txt.find("(", j + m.end())
    if k < 0:
        raise ValueError("%s: no list body" % path)

    # Stop before boundaryField so patch data never leaks into the internal list
    bpos = txt.find("boundaryField", k)
    body = txt[k + 1:] if bpos < 0 else txt[k + 1:bpos]
    body = body.replace("(", " ").replace(")", " ").replace(";", " ")
    arr = np.array(body.split(), dtype=np.float64)
    return n, arr


def read_time_dir(case, time_arg):
    times = [d for d in os.listdir(case)
             if re.fullmatch(r"\d+(\.\d+)?", d)
             and os.path.isdir(os.path.join(case, d))]
    times.sort(key=float)
    if not times:
        sys.exit("no time directories found in %s" % case)
    tdir = times[-1] if time_arg == "latest" else time_arg
    path = os.path.join(case, tdir)
    if not os.path.isdir(path):
        sys.exit("time directory %s does not exist" % path)
    return tdir, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default=DEFAULT_CASE, help="OpenFOAM case directory")
    ap.add_argument("--time", default="latest")
    ap.add_argument("--dx", type=float, default=1.0, help="GADEN cell_size (m)")
    ap.add_argument("--zmax", type=float, default=30.0)
    ap.add_argument("--xmax", type=float, default=100.0)
    ap.add_argument("--ymax", type=float, default=100.0)
    ap.add_argument("--out", default="wind_at_cell_centers.csv")
    ap.add_argument("--no-fill", dest="fill", action="store_false",
                    help="leave bins with no CFD cell centre as 0 0 0")
    ap.set_defaults(fill=True)
    args = ap.parse_args()

    if not os.path.isdir(args.case):
        sys.exit("case directory does not exist: %s" % args.case)
    tdir, tpath = read_time_dir(args.case, args.time)
    print("reading time directory %s" % tdir)

    nC, C = _read_list(os.path.join(tpath, "C"))
    nU, U = _read_list(os.path.join(tpath, "U"))
    # nC/nU are the List<> header counts (cells); the flat arrays hold 3 values
    # per cell for vector fields.
    if C.size != nC * 3:
        sys.exit("C holds %d values, expected %d" % (C.size, nC * 3))
    if U.size != nC * 3:
        sys.exit("U holds %d values, expected %d (%d cells x 3)"
                 % (U.size, nC * 3, nC))
    C = C.reshape(-1, 3)
    U = U.reshape(-1, 3)

    vol_path = os.path.join(tpath, "Vc")
    if not os.path.exists(vol_path):
        alt = os.path.join(tpath, "V")
        vol_path = alt if os.path.exists(alt) else None
    if vol_path:
        nV, V = _read_list(vol_path)
        V = V.reshape(-1)
        if V.size != nC:
            sys.exit("volume field holds %d values, expected %d" % (V.size, nC))
        print("volumes: %s  (min %.3g  max %.3g  total %.1f m3)"
              % (os.path.basename(vol_path), V.min(), V.max(), V.sum()))
    else:
        print("warning: no Vc/V field, using unit weights")
        V = np.ones(nC)

    # ---- binning -------------------------------------------------------
    nx = int(round(args.xmax / args.dx))
    ny = int(round(args.ymax / args.dx))
    nz = int(round(args.zmax / args.dx))

    ix = np.floor(C[:, 0] / args.dx).astype(np.int64)
    iy = np.floor(C[:, 1] / args.dx).astype(np.int64)
    iz = np.floor(C[:, 2] / args.dx).astype(np.int64)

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
    n_binned = int(filled.sum())

    # ---- backfill ------------------------------------------------------
    # The CFD mesh is graded: far from the plant the cells are 10 m across, so
    # only one 1 m GADEN bin in every 50 receives a cell centre.  GADEN needs
    # a value in *every* free cell, so empty bins inherit the nearest CFD cell.
    # Inside the workshop this writes wall-adjacent values into solid cells, but
    # GADEN masks occupied cells from the STL, so those values are never read.
    if args.fill:
        from scipy.spatial import cKDTree

        gx, gy, gz = np.meshgrid(
            (np.arange(nx) + 0.5) * args.dx,
            (np.arange(ny) + 0.5) * args.dx,
            (np.arange(nz) + 0.5) * args.dx,
            indexing="ij")
        gpts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
        empty = ~filled
        tree = cKDTree(C[ok])
        dist, near = tree.query(gpts[empty], k=1, workers=-1)
        u[empty] = U[ok][near, 0]
        v[empty] = U[ok][near, 1]
        ww[empty] = U[ok][near, 2]
        print("backfilled %d empty bins from nearest CFD cell (max d = %.2f m)"
              % (int(empty.sum()), float(dist.max())))
    else:
        gx, gy, gz = np.meshgrid(
            (np.arange(nx) + 0.5) * args.dx,
            (np.arange(ny) + 0.5) * args.dx,
            (np.arange(nz) + 0.5) * args.dx,
            indexing="ij")

    # ---- write ---------------------------------------------------------
    # bincount order is ix-major, then iy, then iz -> meshgrid(indexing="ij")
    data = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel(), u, v, ww])
    # The header is NOT cosmetic.  gaden_core's ParseOpenFoamVectorCloud sniffs
    # only the first comma-separated token of line 1:
    #     contains "Points"  ->  line = px,py,pz,u,v,w
    #     anything else      ->  line = u,v,w,px,py,pz   (values read SWAPPED)
    # So a friendly "x,y,z,u,v,w" header would silently transpose position and
    # velocity.  ParaView's export header is what makes the order unambiguous.
    np.savetxt(args.out, data, fmt="%.6f", delimiter=",",
               header="Points:0,Points:1,Points:2,U:0,U:1,U:2", comments="")

    speed = np.sqrt(u ** 2 + v ** 2 + ww ** 2)
    have = np.ones(nbin, dtype=bool) if args.fill else filled
    print("wrote %s" % args.out)
    print("  points      : %d  (%d x %d x %d @ %.2g m)" % (nbin, nx, ny, nz, args.dx))
    print("  direct bins : %d  (%.1f%%, a CFD cell centre landed inside)"
          % (n_binned, 100.0 * n_binned / nbin))
    print("  other bins  : %d  (%.1f%%) -> %s"
          % (nbin - n_binned, 100.0 * (nbin - n_binned) / nbin,
             "nearest-cell backfill" if args.fill else "left as 0 0 0"))
    print("  speed range : %.3f .. %.3f m/s  (mean %.3f)"
          % (speed[have].min(), speed[have].max(), speed[have].mean()))
    print("  file size   : %.1f MB" % (os.path.getsize(args.out) / 1e6))


if __name__ == "__main__":
    main()
