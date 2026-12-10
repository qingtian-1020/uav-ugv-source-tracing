#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
给 paraview_v8/plume_t*.vti 追加一个 RGBA 颜色数组，让 ParaView 里一次看到三源同屏。

为什么要这个：
  .vti 里三个浓度场是彼此独立的标量，一个 Slice 只能用一个 color map 着色。
  把三源按 GADEN scene1.yaml 的配色合成到 RGBA 通道后，Coloring 选 "plume_rgba"
  就能在一张切面上同时看到红(S1) 蓝(S2) 绿(S3) 三股羽流，0 值处 alpha=0 完全透明。

配色（与 scenes/scene1.yaml 严格一致）：
  红 (255,38,38)   = S1 H2S
  蓝 (38,102,255)  = S2 NH3
  绿 (38,204,77)   = S3 SO2
"""
import glob
import os
import sys

import numpy as np

try:
    import vtk
    from vtk.util import numpy_support
except ImportError:
    sys.exit("需要 vtk")

# 气体名 -> (数组名, RGB 通道索引, 基色 0-1)
CHANNELS = [
    ("S1_H2S_ppm", 0, (1.00, 0.15, 0.15)),
    ("S3_SO2_ppm", 1, (0.15, 0.80, 0.30)),   # 绿走 G 通道
    ("S2_NH3_ppm", 2, (0.15, 0.40, 1.00)),   # 蓝走 B 通道
]
# RGB 通道顺序 -> 基色
BASE = {0: (1.00, 0.15, 0.15), 1: (0.15, 0.80, 0.30), 2: (0.15, 0.40, 1.00)}
DECADES = 4.0        # 显示窗口：cmax*1e-4 ~ cmax，共 4 个数量级
ALPHA_FULL = 0.60    # 峰值处的 alpha，避免完全遮住建筑
ALPHA_GAMMA = 0.8


def process(path):
    r = vtk.vtkXMLImageDataReader()
    r.SetFileName(path)
    r.Update()
    img = vtk.vtkImageData()
    img.DeepCopy(r.GetOutput())
    pd = img.GetPointData()

    n = img.GetNumberOfPoints()
    rgb = np.zeros((n, 3), dtype=np.float64)

    for name, ch, _ in CHANNELS:
        arr = pd.GetArray(name)
        if arr is None:
            print("  跳过：%s 里没有 %s" % (os.path.basename(path), name))
            continue
        a = numpy_support.vtk_to_numpy(arr).astype(np.float64)
        m = float(a.max())
        if m <= 0:
            continue
        # 对数窗口：cmax*1e-3 以下视为 0，cmax 处为 1
        with np.errstate(divide="ignore", invalid="ignore"):
            v = np.where(a > 0, (np.log10(np.maximum(a, 1e-30) / m) + DECADES) / DECADES, 0.0)
        v = np.clip(v, 0.0, 1.0)
        rgb[:, ch] += v * BASE[ch][ch]
        # 其余两个通道按该源基色补一点，避免纯单色
        for c in range(3):
            if c != ch:
                rgb[:, c] += v * BASE[ch][c] * 0.25

    inten = rgb.max(axis=1)
    out = np.zeros((n, 4), dtype=np.uint8)
    with np.errstate(invalid="ignore", divide="ignore"):
        scale = np.where(inten > 1e-6, np.clip(inten, 0, 1) / np.maximum(inten, 1e-6), 0.0)
    for c in range(3):
        out[:, c] = np.where(inten > 1e-6,
                             np.clip(rgb[:, c] / np.maximum(inten, 1e-6), 0, 1) * 255,
                             0).astype(np.uint8)
    out[:, 3] = (np.clip(inten, 0, 1) ** ALPHA_GAMMA * ALPHA_FULL * 255).astype(np.uint8)

    v = numpy_support.numpy_to_vtk(out, deep=True, array_type=vtk.VTK_UNSIGNED_CHAR)
    v.SetName("plume_rgba")
    old = pd.GetArray("plume_rgba")
    if old is not None:
        pd.RemoveArray("plume_rgba")
    pd.AddArray(v)

    w = vtk.vtkXMLImageDataWriter()
    w.SetFileName(path)
    w.SetInputData(img)
    w.SetDataModeToBinary()
    w.Write()

    nz = int((out[:, 3] > 0).sum())
    print("  %-22s 非透明点 %6d / %6d  (%.1f%%)  %.1f MB"
          % (os.path.basename(path), nz, n, 100.0 * nz / n,
             os.path.getsize(path) / 1e6))


def main():
    dst = sys.argv[1] if len(sys.argv) > 1 else "paraview_v8"
    files = sorted(glob.glob(os.path.join(dst, "plume_t*.vti")))
    if not files:
        sys.exit("在 %s 里没找到 plume_t*.vti" % dst)
    for p in files:
        process(p)
    print("\n完成。ParaView 里打开 plume_series.pvd，Representation 选 Slice/Volume，"
          "Coloring 选 plume_rgba。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
