#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GADEN result/iteration_N  ->  ParaView 时序 (.vti 逐帧 + .pvd 集合)

为什么直接解二进制而不走 GADEN player
-------------------------------------
player 的 /odor_value 只能"边播边取"，取到的时刻靠墙钟对齐，抽不到全部 88 帧。
结果文件本身是自描述的：GADEN_RESULT[13] + CompressionMode[1] + UncompressedSize[8]
+ zlib 流；解压后 = 头部(119 B) + [vector 长度 size_t + 300000 个 float32]。
见 gaden_core/src/RunningSimulation.cpp:385-410 与 internal/Serialization.hpp。

轴序（实测反查三个源点，勿改）
------------------------------
扁平下标 idx = k*(NX*NY) + j*NX + i，即 **x 变化最快**，正好是 VTK 的点点序，
所以不需要任何 transpose。验证：S1(24,25) -> i=24 j=25；S2(26,93) -> i=26 j=93 z=4；
S3(62,34) -> i=62 j=34。

用法
----
  python3 export_full_series.py                      # 88 帧 0..174 s -> paraview_v8_full/
  python3 export_full_series.py --out DIR --iters 0:88 --dt 2.0
"""
import argparse
import os
import struct
import sys
import zlib

import numpy as np

try:
    import vtk
    from vtk.util import numpy_support
except ImportError:
    sys.exit("需要 vtk（python3-vtk9）")

NX, NY, NZ = 100, 100, 30
NCELL = NX * NY * NZ

SPECIES = [("sim_s1_h2s", "S1_H2S_ppm"),
           ("sim_s2_nh3", "S2_NH3_ppm"),
           ("sim_s3_so2", "S3_SO2_ppm")]

DEFAULT_BASE = ("/home/cdb/uav_dog_plume/gaden_projects/plant_100m_v8/"
                "environment_configurations/config1")


def decode_result(path):
    """-> float32[NCELL]，扁平序 x 最快"""
    raw = open(path, "rb").read()
    if raw[:12] != b"GADEN_RESULT":
        raise ValueError("%s 不是 GADEN 3.0+ 结果文件（无 GADEN_RESULT 头）" % path)
    mode = raw[13]
    usize = struct.unpack("<Q", raw[14:22])[0]
    if mode == 1:
        buf = zlib.decompress(raw[22:])
    elif mode == 0:
        buf = raw[22:]
    else:
        raise ValueError("%s: 压缩模式 %d (LIBBSC) 未支持" % (path, mode))
    if len(buf) != usize:
        raise ValueError("%s: 解压长度 %d != 头部声明 %d" % (path, len(buf), usize))

    off = len(buf) - NCELL * 4 - 8
    if off < 0:
        raise ValueError("%s: 缓冲太短，不是浓度场" % path)
    n = struct.unpack("<Q", buf[off:off + 8])[0]
    if n != NCELL:
        raise ValueError("%s: 向量长度 %d != %d（可能是 filaments 模式）" % (path, n, NCELL))
    return np.frombuffer(buf, dtype=np.float32, count=NCELL, offset=off + 8)


def read_occupancy(cfg_dir):
    """OccupancyGrid3D.csv -> int8[NCELL]（0 free / 1 obstacle / 2 outlet），x 最快"""
    path = os.path.join(cfg_dir, "OccupancyGrid3D.csv")
    vals = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#") or s == ";":
                continue
            vals.extend(int(v) for v in s.split())
    if len(vals) != NCELL:
        raise ValueError("占据栅格 %d 个值，期望 %d" % (len(vals), NCELL))
    # 文件序：z 外层 / x 中层 / y 内层 -> [z, x, y]；转成 x 最快
    return np.array(vals, dtype=np.int8).reshape(NZ, NX, NY).transpose(0, 2, 1).ravel()


def make_image(arrays, occ, cell):
    img = vtk.vtkImageData()
    img.SetDimensions(NX, NY, NZ)
    img.SetSpacing(cell, cell, cell)
    img.SetOrigin(0.0, 0.0, 0.0)
    img.SetExtent(0, NX - 1, 0, NY - 1, 0, NZ - 1)
    for name, arr in arrays:
        va = numpy_support.numpy_to_vtk(np.ascontiguousarray(arr, dtype=np.float32),
                                        deep=True, array_type=vtk.VTK_FLOAT)
        va.SetName(name)
        img.GetPointData().AddArray(va)
    if occ is not None:
        vo = numpy_support.numpy_to_vtk(np.ascontiguousarray(occ), deep=True,
                                        array_type=vtk.VTK_CHAR)
        vo.SetName("cell_state")
        img.GetPointData().AddArray(vo)
    img.GetPointData().SetActiveScalars(arrays[0][0])
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=DEFAULT_BASE)
    ap.add_argument("--out", default="/home/cdb/uav_dog_plume/paraview_v8_full")
    ap.add_argument("--iters", default="0:88", help="起:止（不含）")
    ap.add_argument("--dt", type=float, default=2.0, help="每帧物理秒数")
    ap.add_argument("--ascii", action="store_true", help="ASCII 输出（大 20 倍，仅调试）")
    args = ap.parse_args()

    i0, i1 = (int(v) for v in args.iters.split(":"))
    os.makedirs(args.out, exist_ok=True)
    occ = read_occupancy(args.base)

    rows = []
    entries = []
    for it in range(i0, i1):
        arrays = []
        for sim, name in SPECIES:
            p = os.path.join(args.base, "simulations", sim, "result", "iteration_%d" % it)
            if not os.path.exists(p):
                sys.exit("缺少 %s" % p)
            arrays.append((name, decode_result(p)))

        img = make_image(arrays, occ, 1.0)
        t = it * args.dt
        fn = "plume_t%05.1f.vti" % t
        w = vtk.vtkXMLImageDataWriter()
        w.SetFileName(os.path.join(args.out, fn))
        w.SetInputData(img)
        if args.ascii:
            w.SetDataModeToAscii()
        else:
            w.SetDataModeToBinary()
            # VTK 9.1 里枚举挂在类上，不在 vtk 模块命名空间
            zlib_mode = getattr(vtk.vtkXMLWriter, "ZLIB_COMPRESSION", 1)
            w.SetCompressorType(zlib_mode)
        w.Write()

        entries.append((t, fn))
        st = [("%s:%.1f" % (n.split("_")[1], a.max())) for n, a in arrays]
        nz = [int((a > 0.1).sum()) for _, a in arrays]
        rows.append((t,) + tuple(float(a.max()) for _, a in arrays) + tuple(nz))
        print("  it=%2d t=%5.0f s  peak %s  >0.1ppm %s"
              % (it, t, " ".join(st), nz), flush=True)

    pvd = os.path.join(args.out, "plume_series.pvd")
    with open(pvd, "w") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write('<VTKFile type="Collection" version="0.1" byte_order="LittleEndian">\n')
        f.write("  <Collection>\n")
        for t, fn in entries:
            f.write('    <DataSet timestep="%.1f" group="" part="0" file="%s"/>\n' % (t, fn))
        f.write("  </Collection>\n</VTKFile>\n")

    csv = os.path.join(args.out, "summary_full.csv")
    with open(csv, "w") as f:
        f.write("t_s,h2s_peak_ppm,nh3_peak_ppm,so2_peak_ppm,"
                "h2s_cells,nh3_cells,so2_cells\n")
        for r in rows:
            f.write("%.1f,%.4f,%.4f,%.4f,%d,%d,%d\n" % r)

    sz = sum(os.path.getsize(os.path.join(args.out, fn)) for _, fn in entries)
    print("\n%d 帧 -> %s（%.1f MB）" % (len(entries), args.out, sz / 1e6))
    print("集合文件：%s" % pvd)
    print("统计：%s" % csv)


if __name__ == "__main__":
    main()
