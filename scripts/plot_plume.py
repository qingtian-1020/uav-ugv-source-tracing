#!/usr/bin/env python3
"""Render plume cross-sections from the .npz files written by export_plume.py.

    plot_plume.py [export_dir]

Outputs, per species (newest snapshot only):
    <species>_plan.png     plan view, max over z  (x horizontal, y vertical)
    <species>_xz_y50.png   vertical section at y = 50 m
    <species>_yz_x20.png   vertical section at x = 20 m
    <species>_yz_x80.png   vertical section at x = 80 m

Why not use the player's /Gas_Distribution marker
    Player::FillMarkerArrayConcentrations pushes round(conc * 0.1) POINTS PER CELL
    into a single visualisation_msgs/Marker.  At the concentrations this scene
    produces (peak ~5e3 ppm) that is ~500 points per cell over 300 000 cells, i.e.
    hundreds of millions of points in one message.  Measured: the topic exists but
    never delivers - `ros2 topic hz /Gas_Distribution` returns nothing while
    /source_visualization runs fine at 1.9 Hz.  Rendering from the exported array
    is both faster and quantitative.

Colour scale is logarithmic because a plume spans 4+ decades; the lower bound is
fixed at 0.1 ppm so consecutive snapshots are directly comparable.

Geometry overlay
    The plan view deliberately uses only the lowest NEAR_GROUND slices to build
    the footprint.  Using the full column would paint the workshop roof (z = 12 m,
    Solid in every footprint cell) as a grey slab and hide the indoor plume.
    Sections use the real slice, so walls and roofs show where they actually are.
"""
import glob
import os
import re
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm, ListedColormap

FLOOR = 0.1            # ppm, colour-scale lower bound
NEAR_GROUND = 6        # slices (m) used to build the plan-view footprint

GEOM_CMAP = ListedColormap(["#a8a8a8"])


def load(path):
    d = np.load(path)
    return d["conc"], d["occ"].astype(np.int8), float(d["cell_size"]), str(d["species"])


def mask_air(field, solid=None):
    """Mask solid cells, clean air and sub-threshold gas so all three show the page.

    Three separate reasons a cell shows nothing, handled on purpose:
      * solid      -> geometry, drawn separately as a grey overlay
      * field <= 0 -> clean air, should show the page, not a colour
      * 0 < f < FLOOR -> below the colour scale.  LEFT UNMASKED these are clipped
        to the lowest colour of `inferno`, which is black, and a 1e-3 ppm halo
        then paints a solid black slab over half the site.  Masking them keeps
        the drawing honest: "nothing visible" means "below 0.1 ppm".
    """
    out = np.array(field, dtype=float)
    out[~np.isfinite(out)] = np.nan
    if solid is not None:
        out[solid] = np.nan
    out[out < FLOOR] = np.nan
    return np.ma.masked_invalid(out)


def draw(ax, img, solid, extent, title, xlabel, ylabel, vmax):
    if solid is not None and solid.any():
        ax.imshow(np.ma.masked_where(~solid, solid.astype(float)),
                  origin="lower", extent=extent, aspect="equal",
                  cmap=GEOM_CMAP, vmin=0, vmax=1,
                  interpolation="nearest", zorder=1)
    cmap = plt.get_cmap("inferno").copy()
    cmap.set_bad((0, 0, 0, 0))
    im = ax.imshow(img, origin="lower", extent=extent, aspect="equal",
                   cmap=cmap, norm=LogNorm(vmin=FLOOR, vmax=max(vmax, FLOOR * 10)),
                   interpolation="nearest", zorder=2)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    ax.tick_params(labelsize=8)
    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])
    return im


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
        "~/uav_dog_plume/plume_export")
    files = sorted(glob.glob(os.path.join(d, "plume_*.npz")))
    if not files:
        sys.exit(f"no plume_*.npz in {d} - run export_plume.py first")

    latest = {}
    for p in files:
        m = re.match(r"plume_(.+)_(\d+)\.npz$", os.path.basename(p))
        if not m:
            continue
        sp, snap = m.group(1), m.group(2)
        if sp not in latest or snap > latest[sp][0]:
            latest[sp] = (snap, p)

    made = []
    for sp, (snap, path) in sorted(latest.items()):
        conc, occ, cs, species = load(path)
        nz, nx, ny = conc.shape
        vmax = float(np.nanmax(conc)) or FLOOR * 10
        print(f"{species:10s} snapshot {snap}  shape {conc.shape}  peak {vmax:.4g} ppm")

        # --- plan view: maximum over all heights --------------------------
        foot = (occ[:NEAR_GROUND] == 1).any(axis=0)              # (nx, ny)
        plan = mask_air(conc.max(axis=0))
        fig, ax = plt.subplots(figsize=(7.6, 6.8))
        im = draw(ax, plan.T, foot.T, (0, nx * cs, 0, ny * cs),
                  f"{species}: column maximum over z (snapshot {snap})\n"
                  f"peak {vmax:.0f} ppm",
                  "x  [m]", "y  [m]  (north)", vmax)
        fig.colorbar(im, ax=ax, label="concentration [ppm]  (blank = clean air)")
        fig.tight_layout()
        out = os.path.join(d, f"{species}_plan.png")
        fig.savefig(out, dpi=130)
        plt.close(fig)
        made.append(out)

        # --- vertical sections -------------------------------------------
        for iy in (50,):
            sec = conc[:, :, iy]
            solid = occ[:, :, iy] == 1
            fig, ax = plt.subplots(figsize=(8.8, 3.6))
            im = draw(ax, mask_air(sec, solid), solid, (0, nx * cs, 0, nz * cs),
                      f"{species}: vertical section at y = {iy} m (snapshot {snap})",
                      "x  [m]", "z  [m]", vmax)
            ax.set_aspect("auto")
            fig.colorbar(im, ax=ax, label="concentration [ppm]")
            fig.tight_layout()
            out = os.path.join(d, f"{species}_xz_y{iy}.png")
            fig.savefig(out, dpi=130)
            plt.close(fig)
            made.append(out)

        for ix in (20, 80):
            sec = conc[:, ix, :]
            solid = occ[:, ix, :] == 1
            fig, ax = plt.subplots(figsize=(8.8, 3.6))
            im = draw(ax, mask_air(sec, solid), solid, (0, ny * cs, 0, nz * cs),
                      f"{species}: vertical section at x = {ix} m (snapshot {snap})",
                      "y  [m]  (north)", "z  [m]", vmax)
            ax.set_aspect("auto")
            fig.colorbar(im, ax=ax, label="concentration [ppm]")
            fig.tight_layout()
            out = os.path.join(d, f"{species}_yz_x{ix}.png")
            fig.savefig(out, dpi=130)
            plt.close(fig)
            made.append(out)

    print("\nwrote:")
    for p in made:
        print("  " + p)


if __name__ == "__main__":
    main()
