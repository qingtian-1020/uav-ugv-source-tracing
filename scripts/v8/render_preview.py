#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
从 paraview_v8_full/ 的 88 帧 .vti 生成预览动画（不依赖 ParaView，纯 matplotlib）。

用途：确认 0..174 s 全过程数据正确，给评审/队友一眼看完整过程。
ParaView 里的正式演示见 docs/11_paraview_full_process.md。

布局：3 行 = S1 H2S(红) / S2 NH3(蓝) / S3 SO2(绿)，每行是 z 方向最大值投影的平面图，
      叠加建筑轮廓（灰），对数色标全程固定。

  python3 render_preview.py                 # -> preview_0_174s.gif
  python3 render_preview.py --still 160      # 只出一张 t=160 s 的 PNG
"""
import argparse
import glob
import os
import re
import sys

import numpy as np
import vtk
from vtk.util import numpy_support

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm
from matplotlib.animation import FuncAnimation, PillowWriter

NX, NY, NZ = 100, 100, 30
SRC = "/home/cdb/uav_dog_plume/paraview_v8_full"

PANELS = [("S1_H2S_ppm", "S1  H2S  (联合车间 房间3，室内重气)", "Reds", 5000.0),
          ("S2_NH3_ppm", "S2  NH3  (罐区 T5 罐顶，高位)", "Blues", 1400.0),
          ("S3_SO2_ppm", "S3  SO2  (中试车间 主实验厅，近密闭)", "Greens", 1150.0)]


def setup_cjk_font():
    """WSL 默认没有中文字体；从 Windows 字体目录装一个，找不到就退回英文。"""
    for p in ("/mnt/c/Windows/Fonts/msyh.ttc", "/mnt/c/Windows/Fonts/simhei.ttf",
              "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if os.path.exists(p):
            try:
                fm.fontManager.addfont(p)
                name = fm.FontProperties(fname=p).get_name()
                plt.rcParams["font.sans-serif"] = [name, "DejaVu Sans"]
                plt.rcParams["axes.unicode_minus"] = False
                return True
            except Exception:
                pass
    return False


def load(path):
    r = vtk.vtkXMLImageDataReader()
    r.SetFileName(path)
    r.Update()
    pd = r.GetOutput().GetPointData()
    out = {}
    for name, *_ in PANELS:
        a = numpy_support.vtk_to_numpy(pd.GetArray(name)).astype(np.float32)
        out[name] = a.reshape(NZ, NY, NX).max(axis=0)          # (ny, nx)
    occ = numpy_support.vtk_to_numpy(pd.GetArray("cell_state")).astype(np.int8)
    foot = (occ.reshape(NZ, NY, NX)[:3] == 1).any(axis=0)       # 0..3 m 的实体
    return out, foot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=SRC)
    ap.add_argument("--out", default=os.path.join(SRC, "preview_0_174s.gif"))
    ap.add_argument("--fps", type=float, default=12.0)
    ap.add_argument("--still", type=float, default=None, help="只出该时刻的 PNG")
    args = ap.parse_args()

    cjk = setup_cjk_font()
    print("中文字体：%s" % ("OK" if cjk else "缺失，用英文标签"))

    files = sorted(glob.glob(os.path.join(args.src, "plume_t*.vti")),
                   key=lambda p: float(re.search(r"t([0-9.]+)\.vti", p).group(1)))
    if not files:
        sys.exit("没有 vti，先跑 export_full_series.py")
    times = [float(re.search(r"t([0-9.]+)\.vti", p).group(1)) for p in files]
    print("%d 帧，t = %.0f .. %.0f s" % (len(files), times[0], times[-1]))

    fields0, foot = load(files[0])
    fig, axes = plt.subplots(3, 1, figsize=(7.4, 12.4))
    imgs = []
    for ax, (name, label, cmap, vmax) in zip(axes, PANELS):
        ax.imshow(np.where(foot, 1.0, np.nan), origin="lower", extent=(0, 100, 0, 100),
                  cmap="Greys", vmin=0, vmax=3, interpolation="nearest", zorder=1)
        c = plt.get_cmap(cmap).copy()
        c.set_bad((1, 1, 1, 0))
        im = ax.imshow(np.where(fields0[name] >= 0.1, fields0[name], np.nan),
                       origin="lower", extent=(0, 100, 0, 100),
                       cmap=c, norm=LogNorm(vmin=0.1, vmax=vmax),
                       interpolation="nearest", zorder=2)
        ax.set_xlim(0, 100)
        ax.set_ylim(0, 100)
        ax.set_ylabel("y [m]  北", fontsize=8)
        ax.tick_params(labelsize=7)
        ax.set_title(label, fontsize=9, loc="left")
        fig.colorbar(im, ax=ax, fraction=0.035, pad=0.015,
                     label="ppm (log)", format="%.4g")
        imgs.append(im)
    axes[-1].set_xlabel("x [m]  东", fontsize=8)
    sup = fig.suptitle("", fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.972))

    def draw(k):
        f, _ = load(files[k])
        for im, (name, *_) in zip(imgs, PANELS):
            im.set_data(np.where(f[name] >= 0.1, f[name], np.nan))
        sup.set_text("chemical_plant_v8   t = %3.0f s / %.0f s   "
                     "（z 向最大值投影，色标全程固定，<0.1 ppm 留白）"
                     % (times[k], times[-1]))

    if args.still is not None:
        k = min(range(len(times)), key=lambda i: abs(times[i] - args.still))
        draw(k)
        out = os.path.join(args.src, "still_t%03.0f.png" % times[k])
        fig.savefig(out, dpi=130)
        plt.close(fig)
        print("wrote %s" % out)
        return

    anim = FuncAnimation(fig, lambda k: draw(k), frames=len(files), blit=False)
    anim.save(args.out, writer=PillowWriter(fps=args.fps), dpi=110)
    plt.close(fig)
    print("wrote %s (%.1f MB)" % (args.out, os.path.getsize(args.out) / 1e6))


if __name__ == "__main__":
    main()
