#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
纯 VTK 渲染羽流切片（不需要 pvpython，也不需要开图形界面）

  python3 vtk_render_slice.py                          # z=1.5，按 S1 着色，最后一帧
  python3 vtk_render_slice.py --field S3_SO2_ppm --z 1.5
  python3 vtk_render_slice.py --frame 0 --out a.png

为什么不用 pvpython：本机只装了 paraview 本体，没有 pvpython/python3-paraview，
但系统 python 自带 vtk 9.1，离屏渲染可用。
"""
import argparse
import glob
import os
import sys

import vtk
from vtk.util import numpy_support


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="paraview_v8")
    ap.add_argument("--field", default="S1_H2S_ppm")
    ap.add_argument("--z", type=float, default=1.5)
    ap.add_argument("--frame", type=int, default=-1)
    ap.add_argument("--vmax", type=float, default=1000.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, "plume_t*.vti")))
    if not files:
        sys.exit("没找到 vti，先跑 npz_to_paraview.py")
    f = files[args.frame]

    r = vtk.vtkXMLImageDataReader()
    r.SetFileName(f)
    r.Update()
    img = r.GetOutput()
    nx, ny, nz = img.GetDimensions()
    sp = img.GetSpacing()
    k = max(0, min(nz - 1, int(round(args.z / sp[2]))))

    # 取一层
    voi = vtk.vtkExtractVOI()
    voi.SetInputData(img)
    voi.SetVOI(0, nx - 1, 0, ny - 1, k, k)
    voi.Update()
    geo = vtk.vtkImageDataGeometryFilter()
    geo.SetInputConnection(voi.GetOutputPort())
    geo.Update()

    lut = vtk.vtkLookupTable()
    lut.SetNumberOfTableValues(256)
    lut.SetHueRange(0.67, 0.0)      # 蓝 -> 红
    lut.SetTableRange(0.0, args.vmax)
    lut.Build()

    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(geo.GetOutputPort())
    mapper.SetScalarModeToUsePointFieldData()
    mapper.SelectColorArray(args.field)
    mapper.SetLookupTable(lut)
    mapper.SetScalarRange(0.0, args.vmax)
    # 注意：不能用 SetUseLookupTableScalarRange(True)，否则色标会用 LUT 自己的
    # 0..1 范围而忽略 vmax（后果：色标显示 0.00~1.00，看起来像归一化过）
    mapper.SetUseLookupTableScalarRange(False)

    actor = vtk.vtkActor()
    actor.SetMapper(mapper)

    ren = vtk.vtkRenderer()
    ren.AddActor(actor)
    ren.SetBackground(1, 1, 1)

    # 光源：顶视图用 headlight
    ren.AutomaticLightCreationOff()
    light = vtk.vtkLight()
    light.SetLightTypeToHeadlight()
    ren.AddLight(light)

    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetPosition(nx * sp[0] / 2.0, ny * sp[1] / 2.0, 200.0)
    cam.SetFocalPoint(nx * sp[0] / 2.0, ny * sp[1] / 2.0, 0.0)
    cam.SetViewUp(0.0, 1.0, 0.0)
    cam.SetParallelScale(ny * sp[1] * 0.55)
    ren.ResetCameraClippingRange()

    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.AddRenderer(ren)
    rw.SetSize(1100, 1100)
    rw.Render()

    # 色标
    bar = vtk.vtkScalarBarActor()
    bar.SetLookupTable(lut)
    bar.SetTitle("")   # 标题会和最大刻度重叠，字段名写进文件名
    bar.SetNumberOfLabels(6)
    bar.SetMaximumWidthInPixels(110)
    bar.SetMaximumHeightInPixels(600)
    ren.AddActor2D(bar)

    rw.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.SetScale(1)
    w2i.Update()
    out = args.out or os.path.join(args.dir, "vtk_slice_%s_z%.1f.png" % (args.field.split("_")[0], args.z))
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(out)
    wr.SetInputConnection(w2i.GetOutputPort())
    wr.Write()
    print("已保存 %s（%s，z=%.1f m，帧 %s）"
          % (out, args.field, k * sp[2], os.path.basename(f)))


if __name__ == "__main__":
    main()
