#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三源羽流俯视合成预览（与 ParaView 里 plume_rgba 的配色一致）。"""
import glob
import os
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch

SRC = "plume_export_v8"
DST = "paraview_v8/rgb_plan_4frames.png"

GAS = {"propanol": (0, "S1 H2S"), "chlorine": (1, "S3 SO2"), "methane": (2, "S2 NH3")}
BASE = {0: (1.00, 0.15, 0.15), 1: (0.15, 0.80, 0.30), 2: (0.15, 0.40, 1.00)}
DECADES = 4.0
ALPHA_FULL = 0.92
ALPHA_GAMMA = 0.8
FRAME_T0, FRAME_DT = 104.0, 12.0


def main():
    frames = {}
    for p in glob.glob(os.path.join(SRC, "plume_*.npz")):
        m = re.search(r"plume_([a-z]+)_(\d+)\.npz$", os.path.basename(p))
        if m and m.group(1) in GAS:
            frames.setdefault(int(m.group(2)), {})[m.group(1)] = p
    idxs = sorted(frames)
    print("帧：", idxs)

    # 全局每源峰值，保证四帧色标一致
    gmax = {g: 0.0 for g in GAS}
    for i in idxs:
        for g, p in frames[i].items():
            c = np.load(p)["conc"]
            gmax[g] = max(gmax[g], float(c.max()))
    print("各源全局峰值 ppm：", {g: round(v, 1) for g, v in gmax.items()})

    fig, axes = plt.subplots(2, 2, figsize=(11, 11))
    for ax, i in zip(axes.flat, idxs):
        rgb = np.zeros((100, 100, 3))
        inten = np.zeros((100, 100))
        for g, p in frames[i].items():
            ch = GAS[g][0]
            c = np.load(p)["conc"].max(axis=0)          # [x, y] 竖柱最大值
            with np.errstate(divide="ignore", invalid="ignore"):
                v = np.where(c > 0,
                             (np.log10(np.maximum(c, 1e-30) / gmax[g]) + DECADES) / DECADES,
                             0.0)
            v = np.clip(v, 0.0, 1.0).T                  # -> [y, x]
            for k in range(3):
                rgb[:, :, k] += v * (BASE[ch][k] if k == ch else BASE[ch][k] * 0.25)
            inten = np.maximum(inten, v)

        with np.errstate(invalid="ignore", divide="ignore"):
            nz = inten > 0
            pure = rgb / np.maximum(inten, 1e-6)[..., None]     # 色相
        w = np.clip(inten, 0, 1) ** ALPHA_GAMMA * ALPHA_FULL    # 强度 -> 遮盖权重
        img = np.clip(1.0 - w[..., None] * (1.0 - pure), 0.0, 1.0)

        ax.imshow(img, origin="lower", extent=(0, 100, 0, 100), interpolation="nearest")
        ax.set_xlim(0, 100); ax.set_ylim(0, 100)
        ax.set_title("t = %.0f s" % (FRAME_T0 + idxs.index(i) * FRAME_DT), fontsize=13)
        ax.set_xlabel("X / m"); ax.set_ylabel("Y / m")
        ax.add_patch(FancyArrowPatch((8, 8), (30, 30), arrowstyle="-|>",
                                     mutation_scale=18, color="k", lw=1.6))
        ax.text(31, 31, "wind 4 m/s", fontsize=9)
        ax.plot([24], [25], marker="o", ms=7, mfc="none", mec="k", mew=1.4)
        ax.plot([26], [93.2], marker="o", ms=7, mfc="none", mec="k", mew=1.4)
        ax.plot([62.2], [34.6], marker="o", ms=7, mfc="none", mec="k", mew=1.4)

    fig.suptitle("Plume RGB composite (column-max over Z)   "
                 "red = S1 H2S   blue = S2 NH3   green = S3 SO2", fontsize=12)
    fig.tight_layout()
    fig.savefig(DST, dpi=130)
    print("已写出", DST, "%.1f MB" % (os.path.getsize(DST) / 1e6))


if __name__ == "__main__":
    main()
