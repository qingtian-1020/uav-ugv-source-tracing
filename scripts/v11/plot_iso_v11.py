#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_iso_v11.py -- chemical_plant_v11 轴测总图（带编号标注 + 车间详图）

左：2.5D 轴测（正交投影，无透视；z 不放大，真实比例）
右上：合成车间平面详图（6 房间 + 中央走廊 + 泄漏路径）
下：编号图例（名称 / 功能 / 尺寸）

投影  sx = (x-y)*cos30,  sy = (x+y)/2 + z
      视线 v = (0.5, 0.5, -0.7071)，法向 v·n < 0 的面为可见面
用法  python plot_iso_v11.py out.png
"""
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.patheffects as mpe
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, FancyArrowPatch
from matplotlib.collections import PolyCollection
import gen_world_v11 as G

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

COS30 = math.sqrt(3.0) / 2.0
V = (0.5, 0.5, -0.7071)
FRAGS = []


def P(x, y, z):
    return ((x - y) * COS30, (x + y) * 0.5 + z)


def _vis(n):
    return n[0] * V[0] + n[1] * V[1] + n[2] * V[2] < -1e-6


def hex2rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


def shade(c, f):
    return tuple(min(1.0, max(0.0, v * f)) for v in c)


def face(pts, n, base, f, edge=None, lw=0.3, alpha=1.0):
    if not _vis(n):
        return
    p2 = [P(*p) for p in pts]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    cz = sum(p[2] for p in pts) / len(pts)
    d = cx * V[0] + cy * V[1] + cz * V[2]
    if edge is None:
        edge = shade(base, f * 0.60)
    c = shade(base, f)
    FRAGS.append((d, p2, (c[0], c[1], c[2], alpha), edge, lw))


def add_box(b, base):
    x0, x1, y0, y1, z0, z1 = b
    face([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], (0, 0, 1), base, 1.16)
    face([(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], (0, -1, 0), base, 0.86)
    face([(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)], (-1, 0, 0), base, 0.66)


def add_vcyl(cx, cy, r, z0, z1, base, n=34):
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        am = (a0 + a1) / 2
        p0 = (cx + r * math.cos(a0), cy + r * math.sin(a0))
        p1 = (cx + r * math.cos(a1), cy + r * math.sin(a1))
        face([(p0[0], p0[1], z0), (p1[0], p1[1], z0),
              (p1[0], p1[1], z1), (p0[0], p0[1], z1)],
             (math.cos(am), math.sin(am), 0), base, 0.74)
    ring = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n), z1)
            for i in range(n)]
    face(ring, (0, 0, 1), base, 1.18)


def add_hcyl_x(cx, cy, cz, r, L, base, n=34):
    x0, x1 = cx - L / 2, cx + L / 2
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        am = (a0 + a1) / 2
        y0, z0 = cy + r * math.cos(a0), cz + r * math.sin(a0)
        y1, z1 = cy + r * math.cos(a1), cz + r * math.sin(a1)
        face([(x0, y0, z0), (x1, y0, z0), (x1, y1, z1), (x0, y1, z1)],
             (0, math.cos(am), math.sin(am)), base, 0.74)
    for xf, nf in ((x1, (1, 0, 0)), (x0, (-1, 0, 0))):
        ring = [(xf, cy + r * math.cos(2 * math.pi * i / n),
                 cz + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
        face(ring, nf, base, 1.05)


def add_hcyl_y(cx, cy, cz, r, L, base, n=34):
    y0, y1 = cy - L / 2, cy + L / 2
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        am = (a0 + a1) / 2
        x0, z0 = cx + r * math.cos(a0), cz + r * math.sin(a0)
        x1, z1 = cx + r * math.cos(a1), cz + r * math.sin(a1)
        face([(x0, y0, z0), (x0, y1, z0), (x1, y1, z1), (x1, y0, z1)],
             (math.cos(am), 0, math.sin(am)), base, 0.74)
    for yf, nf in ((y1, (0, 1, 0)), (y0, (0, -1, 0))):
        ring = [(cx + r * math.cos(2 * math.pi * i / n), yf,
                 cz + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
        face(ring, nf, base, 1.05)


# ======================= 配色 =======================
C_WS = hex2rgb("#4F6E96")
C_UNIT = hex2rgb("#C0653F")
C_OTHER = hex2rgb("#A9A296")
C_HALL2 = hex2rgb("#7D93AE")
C_FENCE = hex2rgb("#C4BFB4")
C_DIKE = hex2rgb("#8C8578")
C_TANK = hex2rgb("#C2CFD8")
CAT = {"hall": C_WS, "unit": C_UNIT, "other": C_OTHER, "fence": C_FENCE,
       "dike": C_DIKE, "east": C_UNIT, "tank": C_OTHER}
NAMED = {"rack_deck": "#8A5537", "rack_c1": "#7E4C31", "rack_c2": "#7E4C31",
         "rack_c3": "#7E4C31", "V1_column": "#A8402B", "D_cols": "#A8402B",
         "bw_W2": "#9D968A", "shed_roof": "#D68F63", "shed_S_1": "#C97E52",
         "shed_S_2": "#C97E52", "shed_W": "#C97E52", "exchanger": "#C0653F"}

# 编号标注锚点（3D 点）与屏幕偏移（point）
CALL = {
    1:  ((26.0, 12.0, 1.2), (-58, 30)),
    2:  ((66.0, 34.0, 7.2), (12, 48)),
    3:  ((90.0, 59.0, 3.6), (62, 26)),
    4:  ((93.0, 48.8, 5.8), (-14, -20)),
    5:  ((100.0, 58.0, 12.0), (-46, -6)),
    6:  ((104.0, 71.0, 12.0), (26, 0)),
    7:  ((103.0, 14.0, 8.0), (24, 20)),
    8:  ((90.0, 31.0, 5.0), (-14, -26)),
    9:  ((100.0, 34.0, 4.5), (22, 8)),
    10: ((11.0, 15.0, 4.5), (-46, 18)),
    11: ((10.0, 30.0, 4.5), (-48, -4)),
    12: ((15.0, 52.0, 9.0), (-44, 24)),
    13: ((9.0, 69.0, 4.5), (-40, 8)),
    14: ((57.0, 3.0, 3.0), (8, -20)),
    15: ((114.0, 36.0, 4.5), (12, 12)),
    16: ((120.0, 68.0, 12.0), (14, 8)),
}


def callout(ax, num, p3, off):
    """把编号锚到 3D 点，虚线引到偏移位置"""
    sx, sy = P(*p3)
    ax.annotate(str(num), xy=(sx, sy), xytext=off, textcoords="offset points",
                fontsize=8.6, weight="bold", color="#1E2833", ha="center", va="center",
                bbox=dict(boxstyle="circle,pad=0.30", fc="white", ec="#3C4855", lw=0.8),
                arrowprops=dict(arrowstyle="-", color="#7A8794", lw=0.6,
                                shrinkA=1, shrinkB=2),
                zorder=40)


def main(out):
    fig = plt.figure(figsize=(18.0, 11.2), dpi=150)
    fig.patch.set_facecolor("white")

    ax = fig.add_axes([0.012, 0.215, 0.622, 0.745])
    axi = fig.add_axes([0.648, 0.300, 0.340, 0.655])
    axl = fig.add_axes([0.012, 0.012, 0.968, 0.190])
    for a in (ax, axi, axl):
        a.axis("off")

    # ---------- 地面 + 分区虚线 ----------
    ax.add_patch(Polygon([P(0, 0, 0), P(125, 0, 0), P(125, 80, 0), P(0, 80, 0)],
                         closed=True, fc="#EDE8DD", ec="#B9B2A4", lw=1.0, zorder=1))
    for name, x0, x1, y0, y1 in G.ZONES:
        pts = [P(x0, y0, 0.04), P(x1, y0, 0.04), P(x1, y1, 0.04), P(x0, y1, 0.04), P(x0, y0, 0.04)]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], ls=(0, (4, 3)),
                color="#A89372", lw=0.85, alpha=0.85, zorder=2, dash_capstyle="round")

    # ---------- 实体 ----------
    FRAGS.clear()
    for n, cat, b, m in G.B:
        add_box(b, hex2rgb(NAMED[n]) if n in NAMED else CAT.get(cat, C_OTHER))
    for c in G.CYLS:
        add_vcyl(c[1], c[2], c[3], c[4], c[5], C_TANK)
    for h in G.HCYLS:
        if h[6] == "x":
            add_hcyl_x(h[1], h[2], h[3], h[4], h[5], C_TANK)
        else:
            add_hcyl_y(h[1], h[2], h[3], h[4], h[5], C_TANK)
    # 车间半透明屋面：让体量读得出来，同时室内隔墙仍可见
    RX0, RX1, RY0, RY1 = 54.0, 78.0, 22.0, 46.0

    FRAGS.sort(key=lambda f: -f[0])
    ax.add_collection(PolyCollection([f[1] for f in FRAGS],
                                     facecolors=[f[2] for f in FRAGS],
                                     edgecolors=[f[3] for f in FRAGS],
                                     linewidths=[f[4] for f in FRAGS], zorder=10))

    # 车间屋面做成"屋顶平面"：半透明，上面直接画房间分区与编号
    ax.add_patch(Polygon([P(RX0, RY0, 7.20), P(RX1, RY0, 7.20), P(RX1, RY1, 7.20), P(RX0, RY1, 7.20)],
                         closed=True, fc="#8FA9C4", ec="#4E6479", lw=1.0,
                         alpha=0.34, zorder=16))
    for nm, cn, x0, x1, y0, y1, func, col in G.ROOMS:
        ax.add_patch(Polygon([P(x0, y0, 7.22), P(x1, y0, 7.22),
                              P(x1, y1, 7.22), P(x0, y1, 7.22)], closed=True,
                             fc=col, ec="#7C93AA", lw=0.45, alpha=0.60, zorder=17))
    ROFF = {"R1": (2.4, 3.4)}
    for nm, cn, x0, x1, y0, y1, func, col in G.ROOMS:
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        cx += ROFF.get(nm, (0, 0))[0]
        cy += ROFF.get(nm, (0, 0))[1]
        if nm == "COR":
            ax.text(*P(cx, cy, 7.26), "走廊", fontsize=5.8, ha="center", va="center",
                    color="#6A6250", style="italic", zorder=18)
        else:
            ax.text(*P(cx, cy, 7.26), nm, fontsize=6.8, ha="center",
                    va="center", color="#1B2733", weight="bold", zorder=18)

    # ---------- 储罐编号 ----------
    offs = {"tank_T2": (-20, 1), "tank_T4": (-16, 1)}
    for c in G.CYLS:
        if c[0].startswith("tank_"):
            sx, sy = P(c[1], c[2], c[5])
            ax.annotate(c[0].replace("tank_", ""), (sx, sy + 0.6),
                        xytext=offs.get(c[0], (0, 4)), textcoords="offset points",
                        fontsize=6.0, ha="center", va="bottom", color="#33404E",
                        zorder=22)
    hx, hy = P(43.5, 13.5, 4.2)
    ax.text(hx, hy + 1.0, "HX-1", fontsize=6.0, ha="center", va="bottom",
            color="#33404E", zorder=22)

    # ---------- 编号标注 ----------
    for num, (p3, off) in CALL.items():
        callout(ax, num, p3, off)

    # ---------- 源 ----------
    for nm, x, y, z, sp, rate, mech, rgb, anchor in G.SOURCES:
        c = hex2rgb("#" + "".join("%02X" % int(float(v) * 255) for v in rgb.split()))
        tag = nm.split("_")[0]
        if tag == "S1":      # 室内源：在屋面上打点，避免被前墙挡住
            sx, sy = P(x, y, 7.30)
            ax.plot([sx, sx], [sy - 6.4, sy - 0.9], color=c, lw=0.8, ls=(0, (2, 2)), zorder=33)
        else:
            sx, sy = P(x, y, z)
        ax.plot([sx], [sy], marker="o", ms=8.6, mfc=c, mec="white", mew=1.3, zorder=35)
        ax.plot([sx], [sy], marker="o", ms=15, mfc="none", mec=c, mew=0.8, alpha=0.55, zorder=34)
        ax.annotate(tag if tag != "S1" else "S1",
                    (sx, sy), xytext={"S1": (0, 12), "S2": (-20, -15),
                                      "S3": (13, -13)}[tag],
                    textcoords="offset points", fontsize=7.4, weight="bold", color=c,
                    ha="center", va="center", zorder=36,
                    path_effects=[mpe.withStroke(linewidth=2.6, foreground="white")])

    # 源参数表（放在场地下方留白处）
    lx, ly = P(4, -7, 0)
    ax.text(lx, ly + 2.6, "泄漏源（贴罐体 / 室内）", fontsize=6.6, weight="bold",
            color="#3E4A57", ha="left", va="bottom", zorder=30)
    rows = [("S1  H2S  130 fil/s   R1 室内地漏      z = 1.00 m", "1.00 0.15 0.15"),
            ("S2  SO2   70 fil/s   T2 罐壁底部法兰  z = 0.65 m", "0.15 0.80 0.30"),
            ("S3  NH3   90 fil/s   HX-1 罐壁接管    z = 2.40 m", "0.15 0.40 1.00")]
    for i, (txt, rgb) in enumerate(rows):
        yy = ly - i * 3.3
        c = hex2rgb("#" + "".join("%02X" % int(float(v) * 255) for v in rgb.split()))
        ax.plot([lx + 1.0], [yy], marker="o", ms=5.4, mfc=c, mec="white", mew=0.9, zorder=30)
        ax.text(lx + 2.6, yy, txt, fontsize=6.4, color="#3E4A57", ha="left",
                va="center", zorder=30)

    # ---------- 风 / 北 / 比例 ----------
    ax.annotate("", xy=(-64.0, 66.0), xytext=(-64.0, 53.0),
                arrowprops=dict(arrowstyle="-|>", color="#2F6E9E", lw=1.7,
                                mutation_scale=14), zorder=30)
    ax.text(-66.5, 51.0, "主导风\nSW 4.0 m/s", fontsize=7.2,
            color="#2F6E9E", ha="left", va="top", weight="bold", linespacing=1.55)

    nx0, nx1 = P(120, 82, 0), P(120, 90, 0)
    ax.annotate("", xy=nx1, xytext=nx0,
                arrowprops=dict(arrowstyle="-|>", color="#5A5A5A", lw=1.1,
                                mutation_scale=10), zorder=30)
    ax.text(nx1[0] - 1.2, nx1[1] + 0.6, "N", fontsize=7.6, color="#5A5A5A", weight="bold",
            ha="right", va="bottom")

    s0, s1 = P(50, -7, 0), P(70, -7, 0)
    ax.plot([s0[0], s1[0]], [s0[1], s1[1]], color="#333", lw=1.4, zorder=30)
    for p in (s0, s1):
        ax.plot([p[0]], [p[1]], marker="|", ms=6, color="#333", zorder=30)
    ax.text((s0[0] + s1[0]) / 2, (s0[1] + s1[1]) / 2 - 1.2, "20 m",
            fontsize=7.0, color="#333", ha="center", va="top")

    ax.set_aspect("equal")
    ax.set_xlim(-78, 116)
    ax.set_ylim(-16, 122)

    # ======================= 右上：车间详图 =======================
    axi.set_aspect("equal")
    axi.set_xlim(52.6, 79.4)
    axi.set_ylim(20.4, 47.6)
    axi.add_patch(Rectangle((52.6, 20.4), 26.8, 27.2, fc="#FBF9F4", ec="#CFC8B8", lw=0.8))

    for nm, cn, x0, x1, y0, y1, func, col in G.ROOMS:
        axi.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=col, ec="none"))
    for n, cat, b, m in G.B:
        if cat == "hall":
            axi.add_patch(Rectangle((b[0], b[2]), b[1] - b[0], b[3] - b[2],
                                    fc="#54606E", ec="none"))

    for nm, cn, x0, x1, y0, y1, func, col in G.ROOMS:
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        area = (x1 - x0) * (y1 - y0)
        if nm == "COR":
            axi.text(x0 + 0.6, cy + 0.8, "中央走廊  4 m × 22 m", fontsize=6.4,
                     ha="left", va="center", color="#6A6250", style="italic")
            axi.text(x0 + 0.6, cy - 0.8, "兼事故排风通道  %.0f m²" % area, fontsize=5.8,
                     ha="left", va="center", color="#8A8270", style="italic")
        else:
            dy = 2.2 if nm == "R1" else 0.0
            bb = dict(boxstyle="round,pad=0.16", fc="white", ec="none", alpha=0.70)
            axi.text(cx, cy + 1.5 + dy, "%s  %s" % (nm, cn), fontsize=6.6, weight="bold",
                     ha="center", va="center", color="#22303D", bbox=bb, zorder=22)
            axi.text(cx, cy - 1.0 + dy, "%s   %.0f m²" % (func, area), fontsize=5.0,
                     ha="center", va="center", color="#4A5563", bbox=bb, zorder=22)

    # 泄漏路径 R1 -> 走廊 -> R4 -> 卷帘门
    path = [(58.5, 27.0), (62.5, 31.0), (62.5, 35.5), (62.5, 41.0), (61.0, 45.0), (61.0, 47.0)]
    axi.plot([p[0] for p in path], [p[1] for p in path], ls=(0, (5, 2.5)),
             color="#C0392B", lw=1.5, zorder=20)
    axi.annotate("", xy=(61.0, 47.2), xytext=(61.0, 44.0),
                 arrowprops=dict(arrowstyle="-|>", color="#C0392B", lw=1.5,
                                 mutation_scale=12), zorder=21)
    axi.text(63.4, 36.9, "泄漏路径\n两次门洞收缩", fontsize=5.7, color="#C0392B",
             va="center", ha="left", linespacing=1.5)

    # 进风
    for gx, gl in ((59.5, "物流门 6 m 进风"), (70.0, "次门 4 m 进风")):
        axi.annotate("", xy=(gx, 23.4), xytext=(gx, 20.9),
                     arrowprops=dict(arrowstyle="-|>", color="#2F6E9E", lw=1.2,
                                     mutation_scale=10), zorder=21)
        axi.text(gx + 0.55, 21.3, gl, fontsize=5.6, color="#2F6E9E", ha="left", va="center")

    sx, sy = 58.5, 27.0
    axi.plot([sx], [sy], marker="o", ms=7.4, mfc="#C0392B", mec="white", mew=1.1, zorder=25)
    axi.annotate("S1  H2S  130 fil/s\nz = 1.0 m", (sx, sy), xytext=(56.0, 24.1),
                 textcoords="data", fontsize=5.8, color="#C0392B", ha="left",
                 va="center", weight="bold", linespacing=1.45, zorder=26,
                 arrowprops=dict(arrowstyle="-", color="#C0392B", lw=0.7,
                                 shrinkA=1, shrinkB=3))

    axi.annotate("", xy=(56.0, 33.4), xytext=(52.9, 30.2),
                 arrowprops=dict(arrowstyle="-|>", color="#2F6E9E", lw=1.1,
                                 mutation_scale=9), zorder=21)
    axi.text(52.75, 29.1, "风", fontsize=6.0, color="#2F6E9E", weight="bold",
             ha="left", va="top")

    axi.text(52.9, 46.9, "合成车间  24 × 24 m   H7.2   室内 %.0f m³"
             % (sum((r[3] - r[2]) * (r[5] - r[4]) for r in G.ROOMS) * 7.2),
             fontsize=7.4, weight="bold", color="#22303D", ha="left", va="bottom")
    axi.text(52.9, 19.9, "6 房间 + 中央走廊；R1 为泄漏源室，气体经 R1→走廊→R4→北卷帘门排出",
             fontsize=6.0, color="#5A5A5A", ha="left", va="top")

    # ======================= 底部图例 =======================
    axl.set_xlim(0, 1)
    axl.set_ylim(0, 1)
    axl.plot([0, 1], [1.0, 1.0], color="#D5CFC2", lw=0.9, clip_on=False)

    axl.text(0.0, 0.985, "编号 · 建筑名称 · 功能说明", fontsize=9.6, weight="bold",
             color="#1E2833", va="top")
    axl.text(0.72, 0.985, "场地 125 × 80 m = 10 000 m²    建筑密度 23.2%    最高结构 12 m",
             fontsize=7.4, color="#6B6B6B", va="top", ha="left")

    ncol, nrow = 4, 4
    for idx, (num, cn, func, dims, cat) in enumerate(G.LABELS):
        c = idx % ncol
        r = idx // ncol
        x = 0.0 + c * 0.25
        y = 0.845 - r * 0.222
        axl.text(x, y, "%d" % num, fontsize=8.4, weight="bold", color="white", va="center",
                 ha="center", bbox=dict(boxstyle="circle,pad=0.26", fc="#3C4855", ec="none"))
        axl.text(x + 0.016, y, cn, fontsize=8.2, weight="bold", color="#1E2833",
                 va="center", ha="left")
        axl.text(x + 0.016, y - 0.062, func, fontsize=6.3, color="#4A5563",
                 va="center", ha="left")
        axl.text(x + 0.016, y - 0.115, dims, fontsize=6.0, color="#8A8578",
                 va="center", ha="left")

    fig.text(0.012, 0.977, "chemical_plant_v11   ·   10 000 m² 化工厂功能分区与泄漏源布置",
             fontsize=15.0, weight="bold", color="#16202B", ha="left", va="top")
    fig.text(0.012, 0.945,
             "三源分散在「多房间室内 / 立式罐罐壁 / 卧式罐罐壁」三种容器与三种释放高度上，"
             "却共用同一条顺风输运轴（x−y = 29.0 / 31.5 / 31.8，极差 2.8 m）",
             fontsize=8.6, color="#54606E", ha="left", va="top")

    fig.savefig(out, facecolor="white")
    print("saved", out)

    inner = sum((r[3] - r[2]) * (r[5] - r[4]) for r in G.ROOMS)
    print("# workshop inner %.0f m2, volume %.0f m3" % (inner, inner * 7.2))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "v11_iso.png")
