#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
export_v4.py -- chemical_plant_v4 / sim_v4_nh3: result/iteration_N -> VTI series,
summary CSV, still PNG and an animated GIF.

Grid: 120 x 80 x 30 @ 1 m, origin (-50, -40, 0)  (GADEN frame == Gazebo frame)
Flat index is x-fastest, which is also VTK's point order -> no transpose.

Usage
  python3 export_v4.py                     # every snapshot into paraview_v4/
  python3 export_v4.py --still 180 --no-gif
"""
import argparse
import os
import struct
import sys
import zlib

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    import vtk
    from vtk.util import numpy_support
except ImportError:
    vtk = None

NX, NY, NZ = 120, 80, 30
NCELL = NX * NY * NZ
X0, Y0, Z0 = -50.0, -40.0, 0.0
SIM = "sim_v4_nh3"
CFG = ("/home/cdb/uav_dog_plume/gaden_projects/plant_v4/"
       "environment_configurations/config1")
OUT = "/home/cdb/uav_dog_plume/paraview_v4"


def decode_result(path):
    raw = open(path, "rb").read()
    if raw[:12] != b"GADEN_RESULT":
        raise ValueError("%s: not a GADEN 3.0 result file" % path)
    mode = raw[13]
    usize = struct.unpack("<Q", raw[14:22])[0]
    if mode == 1:
        buf = zlib.decompress(raw[22:])
    elif mode == 0:
        buf = raw[22:]
    else:
        raise ValueError("%s: compression mode %d unsupported" % (path, mode))
    if len(buf) != usize:
        raise ValueError("%s: %d != %d" % (path, len(buf), usize))
    off = len(buf) - NCELL * 4 - 8
    n = struct.unpack("<Q", buf[off:off + 8])[0]
    if n != NCELL:
        raise ValueError("%s: vector len %d != %d" % (path, n, NCELL))
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)


def write_vti(path, arr, name):
    if vtk is None:
        return
    img = vtk.vtkImageData()
    img.SetDimensions(NX, NY, NZ)
    img.SetSpacing(1.0, 1.0, 1.0)
    img.SetOrigin(X0 + 0.5, Y0 + 0.5, Z0 + 0.5)
    flat = np.ascontiguousarray(arr.ravel(order="C").astype(np.float32))
    va = numpy_support.numpy_to_vtk(flat, deep=1, array_type=vtk.VTK_FLOAT)
    va.SetName(name)
    img.GetPointData().SetScalars(va)
    w = vtk.vtkXMLImageDataWriter()
    w.SetFileName(path)
    w.SetInputData(img)
    w.SetDataModeToAscii()
    w.Write()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--still", type=float, default=180.0)
    ap.add_argument("--no-gif", dest="gif", action="store_false")
    ap.add_argument("--no-vti", dest="vti", action="store_false")
    ap.set_defaults(gif=True, vti=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    res = os.path.join(CFG, "simulations", SIM, "result")
    if not os.path.isdir(res):
        sys.exit("no result dir: %s" % res)
    files = sorted((f for f in os.listdir(res) if f.startswith("iteration_")),
                   key=lambda s: int(s.split("_")[1]))
    print("%d snapshots" % len(files))

    # ------------------------------------------------------------- summary
    rows = []
    peaks = {}
    for f in files:
        it = int(f.split("_")[1])
        arr = decode_result(os.path.join(res, f))
        peaks[it] = arr
        rows.append((it, it * 2.0, float(arr.max()),
                     int((arr > 0.1).sum()), int((arr > 1.0).sum()),
                     int((arr > 10.0).sum()), float(arr.sum())))
        if a.vti:
            write_vti(os.path.join(a.out, "NH3_t%03d.vti" % (it * 2)), arr,
                      "NH3_ppm")
        if it % 15 == 0:
            print("  it %3d  t=%3.0fs  peak %8.1f ppm  >0.1ppm %6d"
                  % (it, it * 2.0, rows[-1][2], rows[-1][3]))

    with open(os.path.join(a.out, "summary.csv"), "w", newline="\n") as fh:
        fh.write("iteration,t_s,peak_ppm,cells_gt_0p1,cells_gt_1,cells_gt_10,"
                 "sum_ppm_m3\n")
        for r in rows:
            fh.write("%d,%.1f,%.3f,%d,%d,%d,%.1f\n" % r)

    if a.vti:
        pvd = ['<?xml version="1.0"?>',
               '<VTKFile type="Collection" version="0.1">', '<Collection>']
        for it, t, *_ in rows:
            pvd.append('  <DataSet timestep="%.1f" group="" part="0" '
                       'file="NH3_t%03d.vti"/>' % (t, int(t)))
        pvd.append('</Collection>')
        pvd.append('</VTKFile>')
        open(os.path.join(a.out, "plume_series.pvd"), "w",
             newline="\n").write("\n".join(pvd) + "\n")

    # ------------------------------------------------------------- stills
    from matplotlib.colors import LogNorm

    norm = LogNorm(vmin=0.1, vmax=max(float(a.max()) for a in peaks.values()))

    def panel(ax, arr, title, vmax=None):
        im = ax.imshow(arr, origin="lower", cmap="inferno",
                       norm=norm, interpolation="nearest",
                       extent=(X0, X0 + NX, Y0, Y0 + NY))
        ax.set_title(title, fontsize=9)
        ax.set_xlabel("x (m)", fontsize=8)
        ax.set_ylabel("y (m)", fontsize=8)
        ax.tick_params(labelsize=7)
        return im

    def snapshot(t):
        # NOTE: key=lambda k: abs(...) must be used with min(), not max().
        # With max() this silently returns the FARTHEST snapshot - the still came
        # out as t = 0 s for weeks because of exactly that.
        it = min(peaks.keys(), key=lambda k: abs(k - t / 2.0))
        return peaks[it], it * 2.0

    arr, tt = snapshot(a.still)
    vmax = float(arr.max())
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.0))
    im = panel(axes[0], arr[0], "z = 0.5 m  (release + dog nose layer)", vmax)
    fig.colorbar(im, ax=axes[0], fraction=0.046, pad=0.04).set_label("NH3 ppm", fontsize=8)
    im = panel(axes[1], arr[3], "z = 3.5 m  (drone altitude)", vmax)
    fig.colorbar(im, ax=axes[1], fraction=0.046, pad=0.04).set_label("NH3 ppm", fontsize=8)
    ax = axes[2]
    # With the south-east wind the centreline is NOT the y of the source: the
    # plume is pushed west along the south face of the main road, so the slice
    # that actually cuts it is y = -13 m (j = 27), not y = -19.5 m.
    vert = arr[:, 31, :]  # y = -9 m slice, already (z, x) -> imshow rows=z
    # .T here is a classic trap: arr is (NZ,NY,NX), so arr[:,j,:] is (NZ,NX)
    # and already has z on the slow axis.  Transposing it stretches 30 z
    # values over 120 rows and the plume appears 20 m up in the air.
    im = ax.imshow(vert, origin="lower", cmap="inferno", norm=norm,
                   aspect="auto", interpolation="nearest",
                   extent=(X0, X0 + NX, Z0, Z0 + NZ))
    ax.set_title("vertical slice y = -9 m (inside the 9 m main road)",
                 fontsize=9)
    ax.set_xlabel("x (m)", fontsize=8)
    ax.set_ylabel("z (m)", fontsize=8)
    ax.tick_params(labelsize=7)
    fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04).set_label("NH3 ppm", fontsize=8)
    fig.suptitle("chemical_plant_v4   NH3 release on storage_tank_1 shell (z = 0.6 m)  "
                 "SE wind 135 deg  t = %.0f s  (peak %.0f ppm)" % (tt, vmax),
                 fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(a.out, "still_t%03d.png" % int(tt)), dpi=150)
    plt.close(fig)
    print("still -> still_t%03d.png" % int(tt))

    # ---------------------------------------------------------------- gif
    if a.gif:
        from PIL import Image
        frames = []
        for it in sorted(peaks):
            arr = peaks[it]
            fig, ax = plt.subplots(figsize=(5.0, 3.6))
            im = ax.imshow(arr[0], origin="lower", cmap="inferno", norm=norm,
                           interpolation="nearest",
                           extent=(X0, X0 + NX, Y0, Y0 + NY))
            ax.set_title("t = %3.0f s   peak %5.0f ppm   >0.1 ppm: %d cells"
                         % (it * 2.0, arr.max(), (arr > 0.1).sum()), fontsize=8)
            ax.set_xlabel("x (m)", fontsize=7)
            ax.set_ylabel("y (m)", fontsize=7)
            ax.tick_params(labelsize=6)
            fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03)
            fig.tight_layout()
            p = os.path.join(a.out, "_f%03d.png" % it)
            fig.savefig(p, dpi=90)
            plt.close(fig)
            frames.append(Image.open(p).convert("P", palette=Image.ADAPTIVE))
        gif = os.path.join(a.out, "preview_v4.gif")
        frames[0].save(gif, save_all=True, append_images=frames[1:],
                       duration=120, loop=0, optimize=True)
        for it in sorted(peaks):
            os.remove(os.path.join(a.out, "_f%03d.png" % it))
        print("gif -> %s" % gif)

    last = rows[-1]
    print("\nfinal t=%.0fs  peak %.0f ppm  >0.1ppm %d cells  >1ppm %d"
          % (last[1], last[2], last[3], last[4]))


if __name__ == "__main__":
    main()
