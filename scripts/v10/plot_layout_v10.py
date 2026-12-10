#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_layout_v10.py -- v10 平面布置图（设计交底图）

左 = 平面几何 + 三条源迹线（是否合一）；右 = 设计逻辑与数字。
用法：python plot_layout_v10.py <out.png>
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, Rectangle

import gen_world_v10 as G

OUT = sys.argv[1] if len(sys.argv) > 1 else "v10_layout_plan.png"

matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

CAT = {
    "fence": ("#B9B9B9", "#B9B9B9", 0.9),
    "dike":  ("#4A4A4A", "#4A4A4A", 1.0),
    "hall":  ("#5E86B5", "#3F5F86", 0.95),
    "unit":  ("#C66A5E", "#9A4A40", 0.95),
    "east":  ("#8C3B33", "#8C3B33", 1.0),
    "other": ("#AFAFAF", "#8A8A8A", 0.9),
}


def col(rgb):
    return "#" + "".join("%02X" % int(float(v) * 255) for v in rgb.split())


fig = plt.figure(figsize=(17.4, 9.4), dpi=150)
ax = fig.add_axes([0.028, 0.045, 0.605, 0.855])
tx = fig.add_axes([0.652, 0.04, 0.335, 0.885])
tx.axis("off")
ax.set_aspect("equal")
ax.set_xlim(-5, 130)
ax.set_ylim(-9, 87)
ax.axis("off")

ax.add_patch(Rectangle((0, 0), 125, 80, fc="#F7F5F1", ec="none", zorder=0))
ax.add_patch(Rectangle((0, 0), 125, 80, fc="none", ec="#DAD5CC", lw=0.8, zorder=1))

for name, cat, b, mat in G.B:
    fc, ec, al = CAT[cat]
    if cat == "fence":
        ax.add_patch(Rectangle((b[0], b[2]), b[1] - b[0], b[3] - b[2],
                               fc=fc, ec="none", alpha=0.5, zorder=2))
        continue
    ax.add_patch(Rectangle((b[0], b[2]), b[1] - b[0], b[3] - b[2],
                           fc=fc, ec=ec, lw=0.55, alpha=al, zorder=3))
    if (b[1] - b[0]) * (b[3] - b[2]) > 110 and b[5] >= 3.0:
        ax.text((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, "%.0f" % b[5], ha="center",
                va="center", fontsize=6.0,
                color="white" if cat in ("hall", "unit", "east") else "#4A4A4A", zorder=4)

for name, cx, cy, r, z0, z1 in G.CYLS:
    ax.add_patch(plt.Circle((cx, cy), r, fc="#C9C9C9", ec="#6E6E6E", lw=0.7, zorder=4))

# ---------- 迹线 ----------
paths = np.load("paths_v10.npz")
for k, s in enumerate(G.SOURCES):
    p = paths["p%d" % k]
    ax.plot(p[:, 0], p[:, 1], ls=(0, (5, 3)), lw=1.15, color=col(s[7]),
            alpha=0.95, zorder=7)

# ---------- 三源 ----------
for k, s in enumerate(G.SOURCES):
    x, y = s[1], s[2]
    c = col(s[7])
    ax.plot([x], [y], marker="o", ms=8.5, mfc=c, mec="white", mew=1.3, zorder=9)
    ax.plot([x], [y], marker="o", ms=14, mfc="none", mec=c, mew=0.8, alpha=0.45, zorder=9)
    ax.text(x + 1.6, y + 1.6, "S%d" % (k + 1), fontsize=7.4, color=c, weight="bold",
            zorder=10, va="bottom")

# ---------- 源图例（放在罐区与车间之间的空地） ----------
bx, by, bw, bh = 22.0, 22.5, 30.5, 16.5
ax.add_patch(Rectangle((bx, by), bw, bh, fc="white", ec="#C9C4BB", lw=0.7,
                       alpha=0.97, zorder=12))
ax.text(bx + 1.2, by + bh - 1.3, "泄漏源 / 释放机理", fontsize=7.0, weight="bold",
        color="#333", va="top", zorder=13)
rows = [("S1", "H2S", "车间R1→北门", 1.0, 130),
        ("S2", "SO2", "围堰→越堰", 0.8, 70),
        ("S3", "NH3", "罩棚→棚口", 1.8, 90)]
for i, (tag, sp, mech, z, r) in enumerate(rows):
    yy = by + bh - 4.4 - i * 3.9
    c = col(G.SOURCES[i][7])
    ax.plot([bx + 1.5], [yy], marker="o", ms=5.4, mfc=c, mec="white", mew=0.9, zorder=13)
    ax.text(bx + 2.9, yy, tag, fontsize=6.8, weight="bold", color=c, va="center", zorder=13)
    ax.text(bx + 6.2, yy, sp, fontsize=6.4, color="#222", va="center", zorder=13)
    ax.text(bx + 10.6, yy, mech, fontsize=6.2, color="#333", va="center", zorder=13)
    ax.text(bx + bw - 1.1, yy, "z%.1f" % z, fontsize=6.0, color="#777",
            va="center", ha="right", zorder=13)

# ---------- 现象标注 ----------
def note(x, y, s, c="#8A6510", fs=6.8, ha="center", va="center", rot=0):
    ax.text(x, y, s, fontsize=fs, color=c, ha=ha, va=va, weight="bold",
            zorder=11, rotation=rot)


note(61.5, 51.5, "① 汇合 A (58,47)", "#B0762A")
note(101.5, 57.0, "② 汇合 B  罩棚", "#B0762A")
note(101.0, 81.5, "③ 塔组 D 12 m 劈流", "#8C3B33")
note(112.0, 57.5, "楔形腔\n4×10 m", "#8C3B33", 6.0, "center")
note(53.0, 5.5, "围堰 28×20 m  H1.2\nSO2 重气滞留（0.8 m/s）", "#3F6B33", 6.3, "left")
note(80.0, 17.0, "车间 24×24 m\n室内 3 240 m³", "#3F5F86", 6.3, "left")
note(16.0, 58.0, "办公楼", "#6E6E6E", 6.2)
note(45.0, 66.0, "中试车间", "#6E6E6E", 6.2)
note(104.0, 9.0, "成品仓库", "#6E6E6E", 6.2)
note(12.0, 16.0, "循环水", "#6E6E6E", 6.0)

# 风向
ax.add_patch(FancyArrowPatch((2, 83), (20, 83), arrowstyle="-|>", mutation_scale=13,
                             lw=2.0, color="#2C5F8A"))
ax.text(21.5, 83, "主导风 SW → NE   4.0 m/s", fontsize=7.6, va="center",
        color="#2C5F8A", weight="bold")

# 45° 顺风轴
ax.plot([18, 108], [0, 78], ls=(0, (1, 4)), lw=1.0, color="#B0762A", alpha=0.7, zorder=2)
ax.text(109.5, 78.5, "x − y = 30", rotation=41, fontsize=6.4, color="#B0762A",
        ha="left", va="bottom")

# 比例尺
ax.add_patch(Rectangle((2, -6.4), 20, 0.9, fc="#333", ec="none"))
ax.text(12, -4.6, "20 m", ha="center", va="bottom", fontsize=6.6, color="#333")
ax.text(24.5, -4.6, "房内数字 = 檐高 m", fontsize=6.2, color="#8A8A8A", va="bottom")

ax.set_title("chemical_plant_v10   ·   125 m × 80 m = 10 000 m²   ·   三源分散｜三种泄漏机理｜共享一条顺风轴",
             fontsize=12.4, weight="bold", loc="left", x=-0.008, y=1.028)

# ================= 右侧面板 =================
tx.text(0.0, 1.0, "为什么源必须分散在同一条顺风轴上", fontsize=12.6, weight="bold",
        color="#1A1A1A", transform=tx.transAxes, va="top")
tx.text(0.0, 0.963,
        "v9 把三个源塞进 8 m 范围 —— 近场形态完全一样，等于一个源贴三个\n"
        "标签，对溯源标定没有信息量。但源一旦散开，重叠就不再是默认结果：\n"
        "45° 风下两条羽流横风向错开 8 m 以上，就退化成两个独立场（v8 IOU=0）。",
        fontsize=8.0, va="top", color="#444444", linespacing=1.6,
        transform=tx.transAxes)

tx.text(0.0, 0.878, "① 分散是手段，共用输运轴才是目的", fontsize=9.0, weight="bold",
        color="#B0762A", transform=tx.transAxes, va="top")
tx.text(0.0, 0.848,
        "三源按工艺链上下游布置（原料罐区 → 合成车间 → 精制装置区），\n"
        "沿 x−y=30 依次排开 36 m / 40 m；x−y 互差 1 m。二维势流代理模型\n"
        "给出的三条迹线，全过程最小间距 0.0 m —— 它们走同一条走廊。",
        fontsize=7.9, va="top", color="#333333", linespacing=1.58,
        transform=tx.transAxes)

tx.text(0.0, 0.755, "② 但三个源各有各的「出厂口」", fontsize=9.0, weight="bold",
        color="#3F5F86", transform=tx.transAxes, va="top")
tx.text(0.0, 0.725,
        "S1 在封闭 R1 内：北门 6 m + 物流门 6 m 形成穿堂风，室内 3 240 m³\n"
        "既是储气罐也是延迟线；S2 在 1.2 m 围堰里，SO2 比空气重、风只有\n"
        "0.82 m/s，气体先积再溢；S3 在罩棚下 1.8 m，出棚后才抬升。\n"
        "同一张浓度图上，三者的时间常数、峰值高度、贴地程度都不同 ——\n"
        "这正是多源溯源要区分的信号。",
        fontsize=7.9, va="top", color="#333333", linespacing=1.58,
        transform=tx.transAxes)

tx.text(0.0, 0.545, "③ 四现象各自的几何载体", fontsize=9.0, weight="bold",
        color="#8C3B33", transform=tx.transAxes, va="top")
tx.text(0.0, 0.515,
        "重叠  A 点 (60,46) S2 绕车间西北角后与 S1 北门出流合流；\n"
        "      B 点在罩棚内与 S3 合流 → 下游单峰带双肩\n"
        "缩颈  车间北墙 y46 与管廊 y48 仅隔 2 m；羽流再经 x78-84 的\n"
        "      6 m 缝进罩棚 6 m 进风口，两处等截面突缩\n"
        "偏转  S2 以 45° 撞车间西墙 (x=54)，贴壁北行 22 m，绕角再转\n"
        "      回 45° —— 一次完整的贴壁—转向—再附\n"
        "捕获  围堰 (重气) / 车间室内 / 罩棚 / 塔组 D 与防爆墙的 4×10 m\n"
        "      楔形腔：四个尺度差一个数量级的死区",
        fontsize=7.7, va="top", color="#333333", linespacing=1.55,
        transform=tx.transAxes)

tx.plot([0, 0.96], [0.243, 0.243], color="#D5D5D5", lw=0.9, transform=tx.transAxes)
tx.text(0.0, 0.226,
        "场地   125 × 80 = 10 000 m²｜40 box + 4 罐｜最高 12 m（CFD 顶面 ≥48 m）\n"
        "密度   建筑占地 27%（未满铺，留出 8–20 m 的街道与堆场）\n"
        "开口   7 处，净宽 4–8 m —— 1 m GADEN 体元下不会被墙封死\n"
        "自检   无体积重叠｜三源各在自己容器内且 ≥1 m 净距｜顺风轴偏差 1 m",
        fontsize=7.3, va="top", color="#6E6E6E", linespacing=1.62,
        transform=tx.transAxes)

tx.text(0.0, 0.098,
        "必须声明的边界：迹线来自二维势流代理模型（无回流、无浮力、无竖向\n"
        "逃逸），它只证明「三条路径共享同一条走廊」这一必要条件；真实的\n"
        "重叠度 / 浓度 / 分层必须由 CFD + GADEN 实测，阈值不作任何承诺。\n"
        "gen_case_v10（STL 分组 → 网格 → 求解 → GADEN 工程）尚未建立。",
        fontsize=7.2, va="top", color="#A33333", linespacing=1.55,
        transform=tx.transAxes)

fig.savefig(OUT, facecolor="white")
print("saved", OUT)
