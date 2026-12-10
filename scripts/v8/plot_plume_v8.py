#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_plume_v8.py  --  three-source plume figures in the scenario colours

Reads the .npz cubes written by scripts/export_plume.py (shape (nz, nx, ny),
indexed [z, x, y], 1 m cells, centres at n + 0.5) and produces

    plume_rgb_plan.png        S1 red / S2 blue / S3 green overlaid,
                              column maximum over z = 0..15 m + tank-farm zoom
    plume_three_panels.png    one panel per species, its own colour map
    plume_rgb_section.png     x-z section at y = 25 m

COLOUR MODEL
    alpha = (c / c_source) ** 0.55, i.e. a pixel is saturated when the local
    concentration reaches the nominal source strength (100 / 90 / 100 ppm).
    Using a percentile of the plume instead would rescale every snapshot and
    make two figures impossible to compare.

WHY COLUMN MAX AND NOT A GROUND SLAB
    S2 is a buoyant NH3 release at z = 4.5 m on top of tank T5: it rises, so a
    z = 0..3 m slab shows literally nothing of it (that is how the blue plume
    first "disappeared").  The column maximum over z = 0..15 m shows every
    source's footprint regardless of release height.

WHY (nx, ny) MUST BE TRANSPOSED BEFORE imshow
    imshow expects rows = y.  Feeding (nx, ny) directly mirrors the field
    across the y = x diagonal - S3 first showed up over the containers instead
    of the pilot hall.
"""
import argparse
import glob
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm
from matplotlib.patches import Patch

# key, label, colour, colormap, aliases in the exported file names
# (export_plume.py tags each npz with GasType::to_string, i.e. the ENUM name:
#  H2S -> propanol, NH3 -> methane, SO2 -> chlorine)
SPECIES = [
    ("s1_h2s", "S1  H$_2$S  (indoor heavy gas)", (0.85, 0.10, 0.10), "Reds",
     ("propanol", "s1_h2s", "h2s")),
    ("s2_nh3", "S2  NH$_3$  (tank top)", (0.10, 0.30, 0.90), "Blues",
     ("methane", "s2_nh3", "nh3")),
    ("s3_so2", "S3  SO$_2$  (pilot hall)", (0.10, 0.65, 0.20), "Greens",
     ("chlorine", "s3_so2", "so2")),
]
SRC_XY = {"s1_h2s": (24.0, 25.0), "s2_nh3": (26.0, 93.2), "s3_so2": (62.2, 34.6)}
REF = {"s1_h2s": 100.0, "s2_nh3": 90.0, "s3_so2": 100.0}
COL = {k: c for k, _, c, _cm, _al in SPECIES}


def load(outdir, tag):
    cubes = {}
    for key, label, rgb, cmap, aliases in SPECIES:
        p = None
        for a in aliases:
            q = os.path.join(outdir, "plume_%s_%s.npz" % (a, tag))
            if os.path.exists(q):
                p = q
                break
        if p is None:
            print("  WARNING: no file for %s in %s" % (key, outdir))
            continue
        d = np.load(p)
        cubes[key] = d["conc"].astype(np.float32)
        cubes.setdefault("_occ", d["occ"].astype(np.int8))
    return cubes


def column(cube, z1=15):
    """maximum over the column z = 0..z1 -> (nx, ny)"""
    return cube[:int(z1)].max(axis=0)


def overlay(cubes, out, z1=15, gamma=0.55):
    nx, ny = list(cubes.values())[0].shape[1:]
    img = np.zeros((nx, ny, 3), dtype=np.float32)
    alpha = np.zeros((nx, ny), dtype=np.float32)
    occ = cubes.get("_occ")
    for key, label, rgb, _cm, _al in SPECIES:
        if key not in cubes:
            continue
        a = np.clip(column(cubes[key], z1) / REF[key], 0, 1) ** gamma
        for c in range(3):
            img[:, :, c] += rgb[c] * a
        alpha = np.maximum(alpha, a)
    img = np.clip(img, 0, 1)
    a3 = np.clip(0.92 * alpha, 0, 1)[:, :, None]
    img = 1.0 * (1 - a3) + img * a3          # composite over white paper

    fig = plt.figure(figsize=(11.2, 6.4), dpi=170)
    gs = fig.add_gridspec(1, 2, width_ratios=[3.0, 1.15], wspace=0.12)
    ax = fig.add_subplot(gs[0, 0])
    axi = fig.add_subplot(gs[0, 1])

    ax.imshow(img.transpose(1, 0, 2), origin="lower", extent=(0, nx, 0, ny))
    if occ is not None:
        ax.contour(np.arange(nx), np.arange(ny),
                   (occ[1] == 1).T.astype(float), levels=[0.5],
                   colors="0.30", linewidths=0.55)
    for key, label, rgb, _cm, _al in SPECIES:
        ax.plot(*SRC_XY[key], marker="*", ms=11, mec="k", mew=0.6, mfc=rgb, zorder=5)
        ax.annotate(key.split("_")[0].upper(), SRC_XY[key], xytext=(5, 4),
                    textcoords="offset points", fontsize=8, color="0.1", zorder=6)
    ax.set_xlim(0, nx)
    ax.set_ylim(0, ny)
    ax.set_aspect("equal")
    ax.set_xlabel("x / m (east)")
    ax.set_ylabel("y / m (north)")
    ax.set_title("chemical_plant_v8  |  column max over z = 0-%.0f m, RGB composite" % z1,
                 fontsize=10)
    ax.grid(color="0.90", lw=0.4)
    handles = [Patch(facecolor=rgb, edgecolor="none",
                     label="%s  (saturates at %.0f ppm)" % (label, REF[key]))
               for key, label, rgb, _cm, _al in SPECIES if key in cubes]
    ax.legend(handles=handles, loc="lower right", fontsize=7, framealpha=0.92)
    ax.annotate("SW wind 4 m/s", xy=(6, 6), xytext=(6, 15), fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=1.2, color="0.3"))

    # --- tank farm zoom: S2 sits 5 m from the north fence, so the plume is
    # swept off site within ~2 s and is only a handful of 1 m cells wide
    zx0, zx1, zy0, zy1 = 16, 50, 78, 100
    axi.imshow(img[zx0:zx1, zy0:zy1].transpose(1, 0, 2), origin="lower",
               extent=(zx0, zx1, zy0, zy1))
    if occ is not None:
        axi.contour(np.arange(zx0, zx1), np.arange(zy0, zy1),
                    (occ[1, zx0:zx1, zy0:zy1] == 1).T.astype(float),
                    levels=[0.5], colors="0.35", linewidths=0.5)
    axi.plot(*SRC_XY["s2_nh3"], marker="*", ms=10, mec="k", mew=0.5,
             mfc=COL["s2_nh3"], zorder=5)
    axi.set_xlim(zx0, zx1)
    axi.set_ylim(zy0, zy1)
    axi.set_aspect("equal")
    axi.tick_params(labelsize=6)
    axi.set_xlabel("x / m", fontsize=7)
    axi.set_ylabel("y / m", fontsize=7)
    axi.set_title("tank farm (S2)  zoom", fontsize=8)
    ax.add_patch(plt.Rectangle((zx0, zy0), zx1 - zx0, zy1 - zy0, fill=False,
                               ec="0.45", lw=0.8, ls="--", zorder=4))

    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)


def panels(cubes, out, z1=15):
    fig, axes = plt.subplots(1, 3, figsize=(13.8, 4.9), dpi=150)
    for ax, (key, label, rgb, cmap, _al) in zip(axes, SPECIES):
        if key not in cubes:
            ax.set_axis_off()
            continue
        s = column(cubes[key], z1)
        vmax = max(float(s.max()), 1.0)
        im = ax.imshow(s.T, origin="lower", extent=(0, s.shape[0], 0, s.shape[1]),
                       cmap=cmap, norm=LogNorm(vmin=max(vmax / 1e3, 0.1), vmax=vmax))
        ax.plot(*SRC_XY[key], marker="*", ms=9, mec="k", mew=0.5, mfc="none")
        ax.set_title("%s\ncolumn max z = 0-%.0f m" % (label, z1), fontsize=9)
        ax.set_xlabel("x / m")
        ax.set_ylabel("y / m")
        ax.set_aspect("equal")
        cb = fig.colorbar(im, ax=ax, shrink=0.82)
        cb.set_label("ppm", fontsize=8)
        cb.ax.tick_params(labelsize=7)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def section(cubes, out, j=None, z1=15, gamma=0.55):
    first = list(cubes.values())[0]
    nz, nx, ny = first.shape
    j = ny // 2 if j is None else j
    img = np.zeros((nz, nx, 3), dtype=np.float32)
    alpha = np.zeros((nz, nx), dtype=np.float32)
    for key, label, rgb, _cm, _al in SPECIES:
        if key not in cubes:
            continue
        s = cubes[key][:, :, j]
        a = np.clip(s / REF[key], 0, 1) ** gamma
        for c in range(3):
            img[:, :, c] += rgb[c] * a
        alpha = np.maximum(alpha, a)
    img = np.clip(img, 0, 1)
    a3 = np.clip(0.92 * alpha, 0, 1)[:, :, None]
    img = 1.0 * (1 - a3) + img * a3

    fig, ax = plt.subplots(figsize=(8.0, 3.6), dpi=160)
    ax.imshow(img, origin="lower", extent=(0, nx, 0, nz), aspect="auto")
    ax.set_xlabel("x / m")
    ax.set_ylabel("z / m")
    ax.set_title("vertical section at y = %.0f m  (RGB composite)" % (j + 0.5),
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="plume_export_v8")
    ap.add_argument("--snapshot", default=None)
    ap.add_argument("--zmax", type=float, default=15.0)
    args = ap.parse_args()

    tags = sorted({re.search(r"_(\d{3})\.npz$", f).group(1)
                   for f in glob.glob(os.path.join(args.dir, "plume_*_*.npz"))
                   if re.search(r"_(\d{3})\.npz$", f)})
    if not tags:
        sys.exit("no plume_*.npz in %s" % args.dir)
    tag = args.snapshot if args.snapshot in tags else tags[-1]
    print("snapshots: %s  -> plotting %s" % (",".join(tags), tag))

    cubes = load(args.dir, tag)
    if not cubes:
        sys.exit("nothing loaded")
    for key, label, _, _cm, _al in SPECIES:
        if key in cubes:
            c = cubes[key]
            print("  %-7s peak %9.3f ppm  cells>0.1ppm %6d"
                  % (key, float(c.max()), int((c > 0.1).sum())))

    o1 = os.path.join(args.dir, "plume_rgb_plan.png")
    overlay(cubes, o1, z1=args.zmax)
    o2 = os.path.join(args.dir, "plume_three_panels.png")
    panels(cubes, o2, z1=args.zmax)
    o3 = os.path.join(args.dir, "plume_rgb_section.png")
    section(cubes, o3, z1=args.zmax)
    print("wrote:\n  %s\n  %s\n  %s" % (o1, o2, o3))


if __name__ == "__main__":
    main()
