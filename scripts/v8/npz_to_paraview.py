#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
npz -> ParaView (.vti + .pvd)

把 plume_export_v8/plume_<gas>_<frame>.npz 转成 ParaView 可播放的时序数据。

要点（改这段代码前必读）：
  1. npz 里的数组轴序是 [z, x, y]，而 VTK 的 ImageData 点位序是 i + nx*(j + ny*k)，
     即 x 变化最快。所以必须 arr.transpose(0, 2, 1) 再 ravel，否则图像会静默转 90°。
  2. vti 是「点数据」在格心，origin=(0,0,0)、spacing=cell_size，所以每个数组看成
     nx*ny*nz 个点，而不是 nx*ny*nz 个单元 —— 这样不需要处理 cell->point 的插值。
  3. 输出一个 .pvd 集合，ParaView 里直接打开 .pvd 就能按物理时间播放。

用法：
  python3 npz_to_paraview.py                       # 默认读 plume_export_v8，写到 paraview_v8
  python3 npz_to_paraview.py --src DIR --dst DIR
  python3 npz_to_paraview.py --check               # 只读回 vti 自检，不写文件
"""
import argparse
import glob
import os
import re
import sys

import numpy as np

try:
    import vtk
    from vtk.util import numpy_support
except ImportError:
    sys.exit("需要 vtk：pip3 install vtk  或  apt install python3-vtk9")


# 文件名里的气体名 -> (显示名, 对应源)
GAS = {
    "propanol": ("S1_H2S_ppm", "S1  H2S  (联合车间房间3)"),
    "methane": ("S2_NH3_ppm", "S2  NH3  (罐区 T5 罐顶)"),
    "chlorine": ("S3_SO2_ppm", "S3  SO2  (中试车间主实验厅)"),
}

# export_plume.py 抽帧时每帧对应的物理时刻（player 0.5 s/帧 x interval 3 -> 6 快照 -> 12 s）
FRAME_DT = 12.0
FRAME_T0 = 104.0

# ---- RGBA 合成参数（与 GADEN scenes/scene1.yaml 的配色保持一致）----
# 为什么在这里做：原先分成两个脚本（npz_to_paraview.py + add_rgb_vti.py），
# 重跑导出会把 plume_rgba 冲掉，必须记得再跑第二条，实际漏过一次。
# 现在合成内联，一条命令出全套。
DECADES = 4.0                      # 显示窗口 cmax*1e-4 ~ cmax
ALPHA_FULL = 0.60
ALPHA_GAMMA = 0.8
# gas -> VTK RGBA 里的颜色通道：R=S1 H2S, G=S3 SO2, B=S2 NH3
CH_OF = {"propanol": 0, "chlorine": 1, "methane": 2}
BASE = {0: (1.00, 0.15, 0.15), 1: (0.15, 0.80, 0.30), 2: (0.15, 0.40, 1.00)}


def build_rgba(img):
    """把三源标量场合成为四通道 RGBA，0 值处 alpha=0（全透明）。"""
    pd = img.GetPointData()
    n = img.GetNumberOfPoints()
    rgb = np.zeros((n, 3))
    inten = np.zeros(n)

    for gas, ch in CH_OF.items():
        arr = pd.GetArray(GAS[gas][0])
        if arr is None:
            continue
        a = numpy_support.vtk_to_numpy(arr).astype(np.float64)
        m = float(a.max())
        if m <= 0:
            continue
        # 对数窗口：cmax*1e-4 以下视为 0，cmax 处为 1
        with np.errstate(divide="ignore", invalid="ignore"):
            v = np.where(a > 0,
                         (np.log10(np.maximum(a, 1e-30) / m) + DECADES) / DECADES,
                         0.0)
        v = np.clip(v, 0.0, 1.0)
        for c in range(3):
            rgb[:, c] += v * (BASE[ch][c] if c == ch else BASE[ch][c] * 0.25)
        inten = np.maximum(inten, v)

    with np.errstate(invalid="ignore", divide="ignore"):
        pure = rgb / np.maximum(inten, 1e-6)[:, None]        # 只保留色相
    rgba = np.zeros((n, 4), dtype=np.uint8)
    rgba[:, :3] = np.clip(pure, 0, 1) * 255
    rgba[:, 3] = (np.clip(inten, 0, 1) ** ALPHA_GAMMA * ALPHA_FULL * 255).astype(np.uint8)

    v = numpy_support.numpy_to_vtk(rgba, deep=True, array_type=vtk.VTK_UNSIGNED_CHAR)
    v.SetName("plume_rgba")
    old = pd.GetArray("plume_rgba")
    if old is not None:
        pd.RemoveArray("plume_rgba")
    pd.AddArray(v)
    return int((rgba[:, 3] > 0).sum())


def collect(src):
    """返回 {frame: {gas: path}}, 以及 occ 路径"""
    frames = {}
    occ = None
    for p in sorted(glob.glob(os.path.join(src, "plume_*.npz"))):
        m = re.search(r"plume_([a-z]+)_(\d+)\.npz$", os.path.basename(p))
        if not m:
            continue
        gas, idx = m.group(1), int(m.group(2))
        if gas not in GAS:
            continue
        frames.setdefault(idx, {})[gas] = p
    for p in sorted(glob.glob(os.path.join(src, "plume_*.npz"))):
        d = np.load(p)
        if "occ" in d.files:
            occ = d["occ"]
            break
    return frames, occ


def make_image(files, occ, cell):
    """把一帧的三股气叠加到同一个 vtkImageData 上"""
    first = np.load(files[sorted(files)[0]])
    conc = first["conc"]
    nz, nx, ny = conc.shape

    img = vtk.vtkImageData()
    img.SetDimensions(nx, ny, nz)          # VTK: (nx, ny, nz)
    img.SetSpacing(cell, cell, cell)
    img.SetOrigin(0.0, 0.0, 0.0)
    img.SetExtent(0, nx - 1, 0, ny - 1, 0, nz - 1)

    for gas, path in files.items():
        name, _ = GAS[gas]
        a = np.load(path)["conc"].astype(np.float32)      # [z, x, y]
        # [z,x,y] -> VTK 点序 (x 最快): transpose 到 [z, y, x] 再 ravel
        flat = np.ascontiguousarray(a.transpose(0, 2, 1)).ravel()
        vtk_arr = numpy_support.numpy_to_vtk(flat, deep=True, array_type=vtk.VTK_FLOAT)
        vtk_arr.SetName(name)
        img.GetPointData().AddArray(vtk_arr)

    if occ is not None:
        o = np.ascontiguousarray(occ.transpose(0, 2, 1)).ravel().astype(np.int8)
        v = numpy_support.numpy_to_vtk(o, deep=True, array_type=vtk.VTK_CHAR)
        v.SetName("cell_state")   # 0=free 1=obstacle 2=outlet
        img.GetPointData().AddArray(v)

    # 让 ParaView 默认按 S1 着色
    img.GetPointData().SetActiveScalars(GAS["propanol"][0])
    n_alpha = build_rgba(img)
    return img, n_alpha


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default="plume_export_v8")
    ap.add_argument("--dst", default="paraview_v8")
    ap.add_argument("--check", action="store_true", help="只读回自检")
    args = ap.parse_args()

    if args.check:
        return verify(args.dst)

    frames, occ = collect(args.src)
    if not frames:
        sys.exit("在 %s 里没找到 plume_*.npz" % args.src)
    os.makedirs(args.dst, exist_ok=True)

    d0 = np.load(list(frames[0].values())[0])
    cell = float(d0["cell_size"]) if "cell_size" in d0.files else 1.0
    nz, nx, ny = d0["conc"].shape
    print("源目录 %s：%d 帧，网格 %d(x) x %d(y) x %d(z)，格距 %.2f m"
          % (args.src, len(frames), nx, ny, nz, cell))

    entries = []
    for i, idx in enumerate(sorted(frames)):
        t = FRAME_T0 + i * FRAME_DT
        img, n_alpha = make_image(frames[idx], occ, cell)
        fn = "plume_t%05.1f.vti" % t
        path = os.path.join(args.dst, fn)
        w = vtk.vtkXMLImageDataWriter()
        w.SetFileName(path)
        w.SetInputData(img)
        w.SetDataModeToBinary()     # 二进制：单帧 0.2~0.5 MB（ASCII 要 5 MB）
        w.Write()
        print("  frame %d -> %s  (t = %.0f s, %.1f MB, RGBA 非透明 %d 点)"
              % (idx, fn, t, os.path.getsize(path) / 1e6, n_alpha))
        entries.append((t, fn))

    pvd = os.path.join(args.dst, "plume_series.pvd")
    with open(pvd, "w") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write('<VTKFile type="Collection" version="0.1" byte_order="LittleEndian">\n')
        f.write("  <Collection>\n")
        for t, fn in entries:
            f.write('    <DataSet timestep="%.1f" group="" part="0" file="%s"/>\n' % (t, fn))
        f.write("  </Collection>\n</VTKFile>\n")
    print("\n集合文件：%s（ParaView 里打开这个，直接按时间播放）" % pvd)


def verify(dst):
    files = sorted(glob.glob(os.path.join(dst, "plume_t*.vti")))
    if not files:
        sys.exit("没找到 vti，先不带 --check 跑一次")
    p = files[0]
    r = vtk.vtkXMLImageDataReader()
    r.SetFileName(p)
    r.Update()
    img = r.GetOutput()
    nx, ny, nz = img.GetDimensions()
    pd = img.GetPointData()
    names = [pd.GetArrayName(i) for i in range(pd.GetNumberOfArrays())]
    print("读回 %s" % os.path.basename(p))
    print("  维数 %d x %d x %d，点数 %d" % (nx, ny, nz, img.GetNumberOfPoints()))
    print("  数组 %s" % names)
    if "plume_rgba" not in names:
        print("  !! 缺 plume_rgba，请重跑一次不带 --check 的命令")
    for name in names:
        if name == "plume_rgba":
            continue
        a = numpy_support.vtk_to_numpy(pd.GetArray(name))
        print("    %-12s min=%.3f max=%.3f" % (name, float(a.min()), float(a.max())))

    # 关键校验：S2(NH3) 的峰值应落在源点 (26, 93.2) 附近
    if "S2_NH3_ppm" in names:
        a = numpy_support.vtk_to_numpy(pd.GetArray("S2_NH3_ppm"))
        idx = int(np.argmax(a))
        i = idx % nx
        j = (idx // nx) % ny
        k = idx // (nx * ny)
        print("\n  S2 峰值点：x=%d y=%d z=%d（源点应为 x=26 y=93 z=4）" % (i, j, k))
        ok = abs(i - 26) <= 2 and abs(j - 93) <= 2
        print("  轴序判定：%s" % ("PASS —— 与 npz[z,x,y] 一致" if ok else "FAIL —— 轴序被转置"))
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
