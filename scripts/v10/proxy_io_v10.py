#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""proxy_io_v10.py -- v10 布局的二维诊断模型（自证用，不是 CFD）

为什么需要它：v8 的教训是"设计意图"和"实际场"可以完全脱节（IOU 实测为 0）。
在花两天跑 OpenFOAM 之前，先用一个 30 s 能跑完的代理模型回答三个问题：
  Q1 三个源的路径在主通道上是否真的汇合？在哪个 x 汇合？
  Q2 主通道/廊桥/塔前是否真的出现加速（隧道效应）？倍率多少？
  Q3 在什阈阈值下重叠、在什么阈值下可分离？（这决定 STE 能不能标定）

模型：二维不可压势流（Laplace，实体为无穿透）+ 一阶迎风平流 + 常扩散系数。
  · 有：绕流、缩颈加速、迎风面滞止、死端滞留、通道输运
  · 无：分离回流、浮力（重气/轻气差异）、竖向分层、真实湍流
  因此本模型只用于判断"通道是否共享"，浓度绝对值无意义，IOU 只看形状。

用法：python3 proxy_io_v10.py [--steps 1500]
输出：proxy_v10.npz + 控制台摘要
"""
import json
import math
import sys

import numpy as np

import gen_world_v10 as G

NX, NY = 125, 80
DX = 1.0
U0 = 2.83          # x 分量 (m/s)
V0 = 2.83          # y 分量 (m/s)
K_TURB = 1.2       # 水平扩散系数 m2/s（Pasquill D 档量级）

# ---------------- 1. 掩膜：z=1.0 层不可穿透 ----------------
X = (np.arange(NX) + 0.5)[None, :].repeat(NY, 0)
Y = (np.arange(NY) + 0.5)[:, None].repeat(NX, 1)
mask = np.zeros((NY, NX), bool)

for name, cat, b, mat in G.B:
    if cat == "fence":          # 围墙 2.2 m，气流实际会翻越，按可穿透处理
        continue
    if b[4] <= 1.0 <= b[5]:
        mask |= (X >= b[0]) & (X <= b[1]) & (Y >= b[2]) & (Y <= b[3])
for name, cx, cy, r, z0, z1 in G.CYLS:
    if z0 <= 1.0 <= z1:
        mask |= ((X - cx) ** 2 + (Y - cy) ** 2) <= r * r

free = ~mask
print("# free cells at z=1.0 : %d / %d (%.1f%%)" % (free.sum(), NX * NY, 100 * free.mean()))

# ---------------- 2. 势流：Laplace, 远场 Dirichlet = 均匀流 ----------------
phi = U0 * X + V0 * Y
phi0 = phi.copy()
inner = np.zeros_like(free)
inner[1:-1, 1:-1] = free[1:-1, 1:-1]

fm_xm = np.roll(free, 1, 0); fm_xm[0, :] = False
fm_xp = np.roll(free, -1, 0); fm_xp[-1, :] = False
fm_ym = np.roll(free, 1, 1); fm_ym[:, 0] = False
fm_yp = np.roll(free, -1, 1); fm_yp[:, -1] = False

for it in range(1200):
    xm = np.roll(phi, 1, 0); xp = np.roll(phi, -1, 0)
    ym = np.roll(phi, 1, 1); yp = np.roll(phi, -1, 1)
    nb = (np.where(fm_xm, xm, phi) + np.where(fm_xp, xp, phi)
          + np.where(fm_ym, ym, phi) + np.where(fm_yp, yp, phi)) / 4.0
    phi = np.where(inner, 0.7 * nb + 0.3 * phi, phi)

u = np.zeros_like(phi)
v = np.zeros_like(phi)
u[:, 1:-1] = (phi[:, 2:] - phi[:, :-2]) / (2 * DX)
v[1:-1, :] = (phi[2:, :] - phi[:-2, :]) / (2 * DX)
u[mask] = 0.0
v[mask] = 0.0
# 尖角处势流解奇异（可达 50 m/s），按 2.5 倍自由流截断，避免 CFL 被一个格点拖死
CAP = 2.5 * 4.0
spd0 = np.hypot(u, v)
clip = np.minimum(1.0, CAP / np.maximum(spd0, 1e-9))
u *= clip
v *= clip
spd = np.hypot(u, v)

print("# potential flow      : |u| mean %.2f  max %.2f m/s  (free field 4.00, cap %.1f)"
      % (spd[free].mean(), spd[free].max(), CAP))
for tag, x0, y0 in [("车间北门口 x61,y47", 61, 47), ("车间东侧通道 x80,y50", 80, 50),
                    ("罩棚内 x90,y60", 90, 60), ("塔前 x98,y70", 98, 70),
                    ("楔形腔 x110,y68", 110, 68), ("围堰内 x36,y10", 36, 10)]:
    print("#   %-24s |u| = %.2f m/s" % (tag, spd[y0, x0]))

# ---------------- 3. 平流扩散 ----------------
srcs = []
for name, x, y, z, sp, rate, mech, rgb in G.SOURCES:
    i, j = int(x), int(y)
    assert free[j, i], "%s lands on a solid cell" % name
    srcs.append((name, i, j, rate))

C = np.zeros((len(srcs), NY, NX))
dt = 0.55 * DX / max(4.0, spd.max() + 1e-6)
steps = int(sys.argv[sys.argv.index("--steps") + 1]) if "--steps" in sys.argv else 2000
print("# dt = %.4f s, steps = %d (%.1f s 物理时间)" % (dt, steps, dt * steps))

uf = 0.5 * (u[:, :-1] + u[:, 1:])
vf = 0.5 * (v[:-1, :] + v[1:, :])
uf[(~free[:, :-1]) | (~free[:, 1:])] = 0.0
vf[(~free[:-1, :]) | (~free[1:, :])] = 0.0
lap_k = K_TURB / DX ** 2


def lap(c):
    out = np.zeros_like(c)
    out[1:-1, 1:-1] = (c[1:-1, 2:] + c[1:-1, :-2] + c[2:, 1:-1] + c[:-2, 1:-1] - 4 * c[1:-1, 1:-1])
    return out


for step in range(steps):
    for k, (name, i, j, rate) in enumerate(srcs):
        C[k, j, i] += rate * dt * 0.05
    for k in range(len(srcs)):
        c = C[k]
        fx = uf * np.where(uf > 0, c[:, :-1], c[:, 1:])
        fy = vf * np.where(vf > 0, c[:-1, :], c[1:, :])
        dc = -(np.pad(fx[:, 1:] - fx[:, :-1], ((0, 0), (1, 1)))
               + np.pad(fy[1:, :] - fy[:-1, :], ((1, 1), (0, 0)))) / DX
        C[k] = np.maximum(c + dt * (dc + lap_k * lap(c)), 0.0)
    C *= free

# ---------------- 4. 指标 ----------------
tot = C.reshape(len(srcs), -1).sum(1)
C = C / tot[:, None, None] * 1e6      # 归一化到 10^6 总量，便于打印

peak = [np.unravel_index(np.argmax(C[k]), C[k].shape) for k in range(len(srcs))]
print("\n# peak (y,x) / value :")
for k, (name, i, j, rate) in enumerate(srcs):
    print("#   %-14s peak at (y=%.0f,x=%.0f) %8.1f ; source (y=%.0f,x=%.0f)"
          % (name, peak[k][0] + 0.5, peak[k][1] + 0.5, C[k][peak[k]], j + 0.5, i + 0.5))

# 每个源按自身 99.5 分位归一 —— 只比形状，不比源强
scale = [float(np.percentile(C[k][free], 99.5)) for k in range(len(srcs))]
print("\n# 各自 99.5 分位剂量 :", ", ".join("%.0f" % s for s in scale))
print("# th%%   面积S1  面积S2  面积S3 | IOU12  IOU13  IOU23 | 三源共存")
rows = []
for th in (0.5, 1, 2, 5, 10, 20, 40):
    m = [C[k] >= th / 100.0 * scale[k] for k in range(3)]
    a = [int(x.sum()) for x in m]
    iou = []
    for p, q in ((0, 1), (0, 2), (1, 2)):
        inter = int((m[p] & m[q]).sum())
        uni = int((m[p] | m[q]).sum())
        iou.append(inter / uni if uni else 0.0)
    all3 = int((m[0] & m[1] & m[2]).sum())
    rows.append(dict(th=th, a=a, iou=iou, all3=all3))
    print("#  %4.1f  %6d  %6d  %6d | %.3f  %.3f  %.3f | %6d"
          % (th, a[0], a[1], a[2], iou[0], iou[1], iou[2], all3))

# 质心与横风散布
print("\n# 羽流质心（质量加权）")
for k, (name, i, j, rate) in enumerate(srcs):
    m = C[k]
    print("#   %-14s centroid (%.1f,%.1f)" % (name, (m * Y).sum() / m.sum(), (m * X).sum() / m.sum()))

# 有多少走到塔前（x=116 断面），有多少留在厂内
xcut = (X >= 116)[0]
res = {}
for k, (name, i, j, rate) in enumerate(srcs):
    pass_east = C[k][:, xcut].sum()
    res[name] = float(pass_east / C[k].sum())
    print("#   %-14s 通过 x=116 断面的质量占比 %.1f%%" % (name, 100 * res[name]))

np.savez_compressed("proxy_v10.npz", C=C, spd=spd, mask=mask, u=u, v=v,
                    meta=json.dumps(dict(rows=rows, pass_east=res)))
print("\n# saved proxy_v10.npz")

# ---------------- 5. 迹线：三条路径是否真的相交 ----------------
def vel(px, py):
    i, j = int(px), int(py)
    if i < 0 or j < 0 or i >= NX or j >= NY or mask[j, i]:
        return None
    return float(u[j, i]), float(v[j, i])


print("\n# 迹线追踪（势流场，dt=0.02 s，步长 <=0.2 m，最长 110 s 物理时间）")
paths = []
for name, i, j, rate in srcs:
    px, py = i + 0.5, j + 0.5        # i = x 索引, j = y 索引
    pts = [(px, py)]
    stuck = 0
    for _ in range(5500):
        w = vel(px, py)
        if w is None:
            break
        if abs(w[0]) + abs(w[1]) < 0.05:
            stuck += 1
            if stuck > 60:
                break
        px += w[0] * 0.02
        py += w[1] * 0.02
        if vel(px, py) is None:      # 撞墙即停，不穿墙
            break
        pts.append((px, py))
        if px > 124.5 or py > 79.5:
            break
    paths.append(pts)
    L = sum(math.hypot(pts[t + 1][0] - pts[t][0], pts[t + 1][1] - pts[t][1])
            for t in range(len(pts) - 1))
    print("#   %-14s 终点 (x=%.0f,y=%.0f)  迹线长 %5.0f m  点数 %d%s"
          % (name, pts[-1][0], pts[-1][1], L, len(pts),
             "  [滞止]" if stuck > 60 else ""))

print("# 路径间最小间距：")
for a in range(3):
    for b in range(a + 1, 3):
        best = 1e9
        for p in paths[a][::2]:
            for q in paths[b][::2]:
                d = math.hypot(p[0] - q[0], p[1] - q[1])
                if d < best:
                    best = d
        print("#   %s <-> %s  %.1f m" % (srcs[a][0][:6], srcs[b][0][:6], best))

np.savez("paths_v10.npz", **{("p%d" % k): np.array(p) for k, p in enumerate(paths)})

