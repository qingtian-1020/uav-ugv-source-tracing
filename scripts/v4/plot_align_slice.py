#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_align_slice.py -- before/after around the source cell.

Two k=0 slices, same frame, same colour scale: left = source declared on the
cell face (22.0, -19.5, 0.6), right = snapped to the cell centre
(22.5, -19.5, 0.5).  Cell borders are drawn so the eight-way split is visible.

Out: paraview_v4/align_slice.png
"""
import os
import struct
import zlib

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.colors import LogNorm

for p in ("~/.fonts/msyh.ttc", "~/.fonts/simhei.ttf"):
    p = os.path.expanduser(p)
    if os.path.exists(p):
        try:
            fm.fontManager.addfont(p)
        except Exception:
            pass
plt.rcParams["font.family"] = "sans-serif"
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

NX, NY, NZ = 120, 80, 30
X0, Y0 = -50.0, -40.0
SIM = os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_v4/environment_configurations/config1/"
    "simulations/sim_v4_nh3")
OUT = os.path.expanduser("~/uav_dog_plume/paraview_v4/align_slice.png")
FRAME = 60


def decode(path):
    raw = open(path, "rb").read()
    mode = raw[13]
    buf = zlib.decompress(raw[22:]) if mode == 1 else raw[22:]
    off = len(buf) - NX * NY * NZ * 4 - 8
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)


def main():
    a_pre = decode(os.path.join(SIM, "result_prealign", "iteration_%d" % FRAME))
    a_post = decode(os.path.join(SIM, "result", "iteration_%d" % FRAME))

    x0, x1, y0, y1 = 17, 28, -25, -14
    i0, i1 = int(x0 - X0), int(x1 - X0)
    j0, j1 = int(y0 - Y0), int(y1 - Y0)
    sub_pre = a_pre[0, j0:j1, i0:i1]
    sub_post = a_post[0, j0:j1, i0:i1]
    vmax = max(sub_pre.max(), sub_post.max())
    norm = LogNorm(vmin=1.0, vmax=max(vmax, 50.0))

    fig, axes = plt.subplots(1, 2, figsize=(12.4, 5.4), constrained_layout=True)
    ext = [X0 + i0, X0 + i1, Y0 + j0, Y0 + j1]
    for ax, arr, title, sp in (
            (axes[0], sub_pre, "吸附前：源声明在格面 (22.0, −19.5, 0.6)", (22.0, -19.5)),
            (axes[1], sub_post, "吸附后：源在格心 (22.5, −19.5, 0.5)", (22.5, -19.5))):
        im = ax.imshow(arr, origin="lower", extent=ext, cmap="turbo", norm=norm,
                       interpolation="nearest", aspect="equal")
        ax.set_xticks(np.arange(ext[0], ext[1] + 0.1, 1.0))
        ax.set_yticks(np.arange(ext[2], ext[3] + 0.1, 1.0))
        ax.grid(color="#ffffff", lw=0.6, alpha=0.45)
        ax.set_xlabel("X / m（东 →）")
        ax.set_ylabel("Y / m（北 ↑）")
        ax.set_title(title, fontsize=11.5, pad=8)
        face = abs(sp[0] - 22.0) < 1e-9
        ax.plot(sp[0], sp[1], marker="o", ms=9, mfc="none",
                mec="#ff2d55" if face else "#00e5a0", mew=2.0,
                label="声明点（压在格面上）" if face else "声明点（格心）")
        if not face:
            ax.plot(22.5, -19.5, marker="+", ms=11, color="#00e5a0", mew=2.2)
        ax.annotate("旧 (22.0, −19.5)" if face else "新 (22.5, −19.5)",
                    xy=(sp[0], sp[1]), xytext=(sp[0] - 2.6, sp[1] - 2.6),
                    color="#ff2d55" if face else "#00e5a0", fontsize=9.5,
                    arrowprops=dict(arrowstyle="->", lw=1.1,
                                    color="#ff2d55" if face else "#00e5a0",
                                    shrinkA=0, shrinkB=6))
    for ax in axes:
        ax.add_patch(plt.Rectangle((22, -20), 1, 1, fill=False, lw=2.2,
                                   edgecolor="#ffd400", zorder=5,
                                   label="源格 (72,20,0) = x[22,23) y[−20,−19)"))
        ax.legend(loc="lower right", fontsize=8.2, framealpha=0.9)
    cb = fig.colorbar(im, ax=axes, shrink=0.86, pad=0.015)
    cb.set_label("NH$_3$ 浓度 / ppm（log）")
    fig.suptitle("frame t=%d s · k=0 层（z 0–1 m）· 同一色标" % (FRAME * 2), fontsize=12.5)
    fig.savefig(OUT, dpi=170)
    js, is_ = int(-19.5 - Y0) - j0, int(22.5 - X0) - i0
    print("-> %s" % OUT)
    print("src cell pre=%.2f post=%.2f ppm ; window max pre=%.2f post=%.2f"
          % (sub_pre[js, is_], sub_post[js, is_], sub_pre.max(), sub_post.max()))


if __name__ == "__main__":
    main()
