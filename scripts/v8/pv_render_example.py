#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
用 pvpython 把 plume_series.pvd 渲染成 PNG（离屏，不需要开界面）

  pvpython pv_render_example.py            # 出 paraview_v8/pv_slice_t140.png
  pvpython pv_render_example.py --z 4.5    # 换高度切片

这段同时是可复用模板：切片 + 颜色表 + 相机，改成体渲染/等值面也在这个骨架上加。
"""
import argparse
import os
import sys

from paraview.simple import (
    OpenDataFile, GetActiveViewOrCreate, Show, Hide, GetColorTransferFunction,
    GetOpacityTransferFunction, Slice, Render, SaveScreenshot, Interact,
    SetActiveSource, rescaleTransferFunction, ResetCamera, RenderAllViews,
)

PV = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pvd", default="../paraview_v8/plume_series.pvd")
    ap.add_argument("--z", type=float, default=1.5, help="切片高度 m")
    ap.add_argument("--field", default="S1_H2S_ppm")
    ap.add_argument("--out", default=None)
    ap.add_argument("--timestep", type=int, default=-1, help="第几帧，-1 = 最后一帧")
    args = ap.parse_args()

    pvd = args.pvd if os.path.isabs(args.pvd) else os.path.join(PV, args.pvd)
    if not os.path.exists(pvd):
        sys.exit("找不到 %s（先跑 npz_to_paraview.py）" % pvd)

    view = GetActiveViewOrCreate("RenderView")
    view.ViewSize = [1200, 1000]

    src = OpenDataFile(pvd)
    Show(src, view)
    Hide(src, view)

    # 时间轴定位
    scene = src
    ts = scene.TimestepValues
    if args.timestep >= 0:
        scene.UpdatePipeline(time=ts[min(args.timestep, len(ts) - 1)])

    sl = Slice(Input=scene)
    sl.SliceType = "Plane"
    sl.SliceType.Origin = [50.0, 50.0, args.z]
    sl.SliceType.Normal = [0.0, 0.0, 1.0]
    Show(sl, view)

    rep = Show(sl, view)
    rep.SetScalarBarVisibility(view, True)
    lut = GetColorTransferFunction(args.field)
    # 对数色标更适合跨 4 个量级的浓度
    lut.MapControlPointsToLogSpace()
    lut.UseLogScale = 1
    lut.RescaleTransferFunction(1.0, 2000.0)
    rep.LookupTable = lut
    rep.ColorArrayName = ["POINTS", args.field]

    ResetCamera(view)
    view.CameraPosition = [50.0, -60.0, 140.0]
    view.CameraFocalPoint = [50.0, 50.0, 0.0]
    view.CameraViewUp = [0.0, 0.0, 1.0]
    RenderAllViews()

    out = args.out or os.path.join(PV, "pv_slice_t%.1f.png" % args.z)
    SaveScreenshot(out, view, ImageResolution=[1200, 1000])
    print("已保存 %s" % out)


if __name__ == "__main__":
    main()
