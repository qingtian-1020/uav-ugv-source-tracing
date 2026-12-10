#!/usr/bin/env python3
"""Turn the exported .npz sequence into a moving picture of the dispersion.

    animate_plume.py                 # every species -> <species>_anim.gif
    animate_plume.py --show          # live window (needs WSLg / X)
    animate_plume.py --fps 8 --dir ~/uav_dog_plume/plume_export

Why a GIF and not RViz: the player's /Gas_Distribution marker packs
round(conc*0.1) POINTS PER CELL into one Marker, which at 5e3 ppm is hundreds of
millions of points -- the topic exists but never delivers.  The npz series is the
same data, already decimated, and GIFs open straight in VS Code's image preview.

Colour scale is fixed over the whole sequence (not per frame) so the plume really
does look like it is growing instead of just changing colour.
"""
import argparse
import glob
import os
import re
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg" if "--show" not in sys.argv else matplotlib.get_backend())
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import LogNorm, ListedColormap

FLOOR = 0.1          # ppm, must match plot_plume.py
NEAR_GROUND = 6      # slices used for the plan-view footprint
GEOM_CMAP = ListedColormap(["#a8a8a8"])


def mask_air(field):
    out = np.array(field, dtype=float)
    out[~np.isfinite(out)] = np.nan
    out[out < FLOOR] = np.nan
    return np.ma.masked_invalid(out)


def series(d, species):
    files = []
    for p in sorted(glob.glob(os.path.join(d, "plume_*.npz"))):
        m = re.match(r"plume_(.+)_(\d+)\.npz$", os.path.basename(p))
        if m and m.group(1) == species:
            files.append((m.group(2), p))
    return [p for _, p in sorted(files)]


def run(d, species, fps, show):
    paths = series(d, species)
    if len(paths) < 2:
        print(f"skip {species}: only {len(paths)} snapshot(s)")
        return None

    first = np.load(paths[0])
    cs = float(first["cell_size"])
    occ = first["occ"].astype(np.int8)
    nz, nx, ny = first["conc"].shape
    foot = (occ[:NEAR_GROUND] == 1).any(axis=0).T

    vmax = max(float(np.load(p)["conc"].max()) for p in paths)
    vmax = max(vmax, FLOOR * 10)
    print(f"{species}: {len(paths)} frames, peak over run {vmax:.0f} ppm")

    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    extent = (0, nx * cs, 0, ny * cs)
    ax.imshow(np.ma.masked_where(~foot, foot.astype(float)), origin="lower",
              extent=extent, cmap=GEOM_CMAP, vmin=0, vmax=1,
              interpolation="nearest", zorder=1)
    cmap = plt.get_cmap("inferno").copy()
    cmap.set_bad((0, 0, 0, 0))
    img = ax.imshow(mask_air(np.load(paths[0])["conc"].max(axis=0)).T,
                    origin="lower", extent=extent, cmap=cmap,
                    norm=LogNorm(vmin=FLOOR, vmax=vmax),
                    interpolation="nearest", zorder=2)
    ax.set_xlim(0, nx * cs)
    ax.set_ylim(0, ny * cs)
    ax.set_xlabel("x  [m]", fontsize=9)
    ax.set_ylabel("y  [m]  (north)", fontsize=9)
    ax.tick_params(labelsize=8)
    fig.colorbar(img, ax=ax, label="concentration [ppm]  (blank = clean air)")
    title = ax.set_title("", fontsize=10)
    fig.tight_layout()

    def update(k):
        plan = np.load(paths[k])["conc"].max(axis=0)
        img.set_data(mask_air(plan).T)
        title.set_text(f"{species}: plan view, max over z   "
                       f"frame {k + 1}/{len(paths)}   peak {plan.max():.0f} ppm")
        return img, title

    if show:
        anim = FuncAnimation(fig, update, frames=len(paths), interval=1000 // fps,
                             blit=False, repeat=True)
        plt.show()
        return None

    out = os.path.join(d, f"{species}_anim.gif")
    anim = FuncAnimation(fig, update, frames=len(paths), blit=False)
    anim.save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)
    print("  wrote " + out + f"  ({os.path.getsize(out) / 1e6:.1f} MB)")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=os.path.expanduser("~/uav_dog_plume/plume_export"))
    ap.add_argument("--fps", type=float, default=6.0)
    ap.add_argument("--show", action="store_true", help="open a live window instead of a GIF")
    args = ap.parse_args()

    species = set()
    for p in glob.glob(os.path.join(args.dir, "plume_*.npz")):
        m = re.match(r"plume_(.+)_(\d+)\.npz$", os.path.basename(p))
        if m:
            species.add(m.group(1))
    if not species:
        sys.exit(f"no plume_*.npz in {args.dir}")

    made = [run(args.dir, s, args.fps, args.show) for s in sorted(species)]
    print("\ndone:", [m for m in made if m])


if __name__ == "__main__":
    main()
