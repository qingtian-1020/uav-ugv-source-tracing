#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_layout_v9.py -- 平面布置图（设计交底用）
读 worlds/v9_geometry.json，输出 100x100 厂区平面图 + 四现象标注
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

SRC = sys.argv[1]
OUT = sys.argv[2]

geo = json.load(open(SRC, encoding="utf-8"))
obs = {o["name"]: o for o in geo["obstacles"]}

C_WARE, C_FRAME, C_TOWER, C_AUX = "#7F9DB9", "#B85450", "#8B2E2E", "#9A9A9A"
C_FENCE, C_DIKE, C_TANK = "#3F3F3F", "#B0A090", "#CFCFCF"
C_FLOW = "#B8860B"


def style(n):
    if n.startswith("fence"):
        return C_FENCE
    if n.startswith("dike"):
        return C_DIKE
    if n.startswith(("L1", "L3", "rack")):
        return C_WARE
    if n.startswith(("L2", "C2")):
        return C_FRAME
    if n.startswith("D_"):
        return C_TOWER
    return C_AUX


fig = plt.figure(figsize=(16.2, 9.2), dpi=150)
ax = fig.add_axes([0.052, 0.055, 0.455, 0.86])
tx = fig.add_axes([0.515, 0.055, 0.475, 0.86])
tx.axis("off")
tx.set_xlim(0, 1)
tx.set_ylim(0, 1)

ax.set_xlim(-5, 105)
ax.set_ylim(-5, 115)
ax.set_aspect("equal")
ax.set_facecolor("#F8F9FB")
ax.grid(True, ls=":", lw=0.45, color="#CDD2D8", zorder=0)
ax.set_xticks(range(0, 101, 20))
ax.set_yticks(range(0, 101, 20))
ax.tick_params(labelsize=8, colors="#666666")
ax.set_xlabel("x / m  (东)", fontsize=9.5, color="#444444")
ax.set_ylabel("y / m  (北)", fontsize=9.5, color="#444444")
for s in ("top", "right"):
    ax.spines[s].set_visible(False)

# ---------- 底纹：峡谷 / 凹腔 ----------
ax.add_patch(Rectangle((26, 40), 40, 8, fc="#F6C667", ec="#D89B2C", lw=1.2,
                       alpha=0.35, ls="--", zorder=1))
ax.add_patch(Rectangle((58, 42), 6, 6, fc="#E9A93C", ec="#B87C10", lw=1.0,
                       alpha=0.30, zorder=1))
ax.add_patch(Rectangle((26, 58), 40, 8, fc="#9CC3D2", ec="#4F7F92", lw=1.0,
                       alpha=0.25, ls="--", zorder=1))
ax.add_patch(Rectangle((44, 34), 8, 6, fc="#E8A0A0", ec="#B85450", lw=1.0,
                       alpha=0.55, zorder=1))
ax.add_patch(Rectangle((84, 33), 6, 12, fc="#8B2E2E", ec="#8B2E2E", lw=1.0,
                       alpha=0.25, zorder=1))

# ---------- 实体 ----------
for n, o in obs.items():
    if n == "ground":
        continue
    b = o["bbox"]
    w, h = b[1] - b[0], b[3] - b[2]
    if o["prims"][0]["kind"] == "cylinder":
        ax.add_patch(Circle(((b[0] + b[1]) / 2, (b[2] + b[3]) / 2), w / 2,
                            fc=C_TANK, ec="#6B6B6B", lw=0.8, zorder=3))
        continue
    ax.add_patch(Rectangle((b[0], b[2]), w, h, fc=style(n), ec="#242424",
                           lw=0.9, zorder=3))
    if w * h > 80:
        ax.text(b[0] + w / 2, b[2] + h / 2 + 1.1, "H %.0f m" % b[5], ha="center",
                va="center", fontsize=7.6, color="white", zorder=4, weight="bold")
        ax.text(b[0] + w / 2, b[2] + h / 2 - 2.0, n.split("_")[0], ha="center",
                va="center", fontsize=6.8, color="white", alpha=0.9, zorder=4)

# ---------- 主导风（围墙上方留白） ----------
ax.add_patch(FancyArrowPatch((4, 104), (16, 112.5), arrowstyle="-|>",
                             mutation_scale=15, lw=2.2, color="#2C6E8F",
                             zorder=6))
ax.text(18, 108.5, "主导风  西南 SW  ·  4.0 m/s  ·  入射角 45°",
        fontsize=9.2, color="#2C6E8F", va="center", ha="left", weight="bold")

# ---------- 三源 ----------
SRCS = [("S1", 18.0, 38.0, "S1", "#D62728"), ("S2", 21.0, 42.0, "S2", "#1F5FBF"),
        ("S3", 17.0, 46.0, "S3", "#2CA02C")]
for tag, x, y, lbl, c in SRCS:
    ax.plot([x], [y], marker="o", ms=10, mfc=c, mec="white", mew=1.4, zorder=8)
    ax.text(x, y + 1.5, lbl, fontsize=6.6, color=c, weight="bold",
            ha="center", va="bottom", zorder=9)

# 三源参数表（左下空场，颜色与点位一致）
TAB = [("S1  H2S    130 fil/s    z 0.8 m   重气", "#D62728", 31.6),
       ("S2  NH3     90 fil/s    z 2.5 m   轻气", "#1F5FBF", 28.8),
       ("S3  SO2     70 fil/s    z 1.5 m   重气", "#2CA02C", 26.0)]
ax.text(1.0, 34.0, "泄漏源（横向错开 5.0 / 5.7 / 8.1 m）", fontsize=6.8,
        color="#444444", ha="left", va="bottom", weight="bold")
for s, c, yy in TAB:
    ax.text(1.0, yy, s, fontsize=6.9, color=c, ha="left", va="center",
            weight="bold")

# ---------- 流路 ----------
def arrow(p0, p1, c=C_FLOW, lw=2.2, ms=15, al=1.0, ls="-"):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=ms,
                                 lw=lw, color=c, alpha=al, zorder=7, ls=ls))


arrow((18, 38), (26.5, 43), C_FLOW, 1.3, 11, 0.8)
arrow((21, 42), (27.5, 43.6), C_FLOW, 1.3, 11, 0.8)
arrow((17, 46), (27.5, 45.2), C_FLOW, 1.3, 11, 0.8)
arrow((34, 44), (56, 44), C_FLOW, 2.6, 18)
arrow((60, 44), (67, 44), C_FLOW, 2.3, 16)
arrow((67.2, 44.2), (74.5, 40.0), C_TOWER, 2.0, 14, 0.9)
arrow((67.2, 45.0), (74.5, 50.5), C_TOWER, 2.0, 14, 0.9)
arrow((84.4, 51.0), (86.6, 45.5), C_TOWER, 1.4, 12, 0.6, "--")

# ---------- 现象徽标 ----------
BADGES = [("1", 40, 47.2, "#B8860B"), ("2", 61, 47.2, "#8C6D1F"),
          ("3", 69.5, 34.4, "#8B2E2E"), ("4", 87, 39, "#6B1F1F")]
for t, x, y, c in BADGES:
    ax.plot([x], [y], marker="o", ms=15, mfc=c, mec="white", mew=1.6, zorder=11)
    ax.text(x, y - 0.15, t, fontsize=8.2, color="white", ha="center",
            va="center", weight="bold", zorder=12)

# ---------- 说明引线 ----------
ax.annotate("侧凹槽 P  8 × 6 m\n半封闭 → 滞留", (48, 36.5), xytext=(30, 25.5),
            fontsize=7.3, color="#A03A3A", ha="left", linespacing=1.35,
            arrowprops=dict(arrowstyle="->", color="#A03A3A", lw=0.9))
ax.annotate("C2 死端腔  8 × 40 m\n仅东口开放", (46, 62), xytext=(12, 70),
            fontsize=7.3, color="#3E7186", ha="left", linespacing=1.35,
            arrowprops=dict(arrowstyle="->", color="#3E7186", lw=0.9))
ax.annotate("起降点 (12, 89)", (12, 89), xytext=(2, 94), fontsize=7.2,
            color="#555555", ha="left",
            arrowprops=dict(arrowstyle="-", color="#888888", lw=0.7))
ax.annotate("罐区  4 × φ5.0 × 3.0 m\n防火堤 1.2 m（南侧堤门 3 m）", (15, 15),
            xytext=(27, 12), fontsize=7.2, color="#7A6A55", ha="left",
            linespacing=1.35,
            arrowprops=dict(arrowstyle="-", color="#B0A090", lw=0.7))
ax.text(28.6, 44.3, "C1", fontsize=8.0, color="#7A5A0C", ha="left",
        va="center", weight="bold", zorder=12)

# ---------- 图内图例 ----------
lg = [("1", "多源重叠", "#B8860B"), ("2", "隧道加速", "#8C6D1F"),
      ("3", "羽流偏转", "#8B2E2E"), ("4", "捕获滞留", "#6B1F1F")]
ax.add_patch(Rectangle((64, 1.0), 36, 15.5, fc="white", ec="#C9CED4", lw=0.9,
                       alpha=0.96, zorder=9))
for i, (t, name, c) in enumerate(lg):
    yy = 13.2 - i * 3.5
    ax.plot([66.5], [yy], marker="o", ms=10, mfc=c, mec="none", zorder=11)
    ax.text(66.5, yy - 0.15, t, fontsize=6.8, color="white", ha="center",
            va="center", weight="bold", zorder=12)
    ax.text(69.3, yy, name, fontsize=7.6, color="#333333", va="center",
            zorder=11)

# ---------- 比例尺 ----------
ax.add_patch(Rectangle((62, 104.6), 20, 0.7, fc="#333333", ec="none", zorder=6))
ax.text(72, 102.9, "20 m", fontsize=7.4, color="#333333", ha="center",
        va="bottom")

fig.suptitle("chemical_plant_v9   ·   100 m × 100 m 化工厂平面布置（四现象标定版）",
             fontsize=13.5, weight="bold", x=0.028, ha="left", y=0.968)

# ================= 右侧文字面板 =================
tx.text(0.0, 1.0, "设计逻辑：把四种流动现象落成四个「站点」", fontsize=13.0,
        weight="bold", va="top", color="#1A1A1A")
tx.text(0.0, 0.958,
        "低层外泄路径被几何唯一化 —— 三源只能共用同一条峡谷，\n"
        "「重叠」于是不再是概率事件，而是边界条件。",
        fontsize=9.4, va="top", color="#555555", linespacing=1.55)

rows = [
    ("P1   多源羽流重叠   ★ 主目标", "#B8860B",
     "C1 是 x = 26 处 y ∈ [40, 48] 唯一的低层缺口，三条带把它夹成 8 m 断面。\n"
     "三源横向错开 5.0 / 5.7 / 8.1 m，45° 风把它们扫进同一断面。\n"
     "验收：三源共存格 ≥ 200（>1 ppm）｜重叠带沿程 ≥ 15 m｜任一对 IOU ≥ 0.20\n"
     "　　　出口横剖面呈「单峰 + 双肩」；单源专属瓣保留 10–15 m 供标定"),
    ("P2   隧道效应 Channeling", "#8C6D1F",
     "净宽 8 m / 北墙高 9 m → W/H = 0.89，处在 skimming 流型涡强峰值。\n"
     "x 58–64 加管廊凸台，净宽 8 → 6 m 造缩颈（文丘里）。\n"
     "验收：缩颈处 |U| ≥ 1.25 × 同高度来流沿轴分量（≥ 2.6 m/s）\n"
     "　　　峡谷内 σ_y ≤ 同距离开敞场 60%"),
    ("P3   羽流偏转 Deflection", "#8B2E2E",
     "12 m 塔组 D 正对峡谷出口，轴线 y ≈ 44 被 5 : 3 劈成南北两瓣。\n"
     "验收：出口后 1H 处轴线横移 |Δy| ≥ 4 m，横剖面出现双峰；\n"
     "　　　D 迎风面 (x = 72) 出现驻点高压 + 高浓度贴壁"),
    ("P4   捕获效应 Trapping", "#6B1F1F",
     "D 背风 6 × 12 m 凹腔（南/北各 3 m 开口）+ 仓库侧凹槽 P 8 × 6 m。\n"
     "验收：腔内均值 / 峡谷均值 ≥ 2.0｜停源后 e-folding ≥ 25 s\n"
     "　　　腔内 |U| ≤ 0.3 × 峡谷内 |U|"),
]
y = 0.885
for head, c, body in rows:
    tx.add_patch(Rectangle((0.0, y - 0.016), 0.010, 0.019, fc=c, ec="none",
                           transform=tx.transAxes, clip_on=False))
    tx.text(0.024, y, head, fontsize=10.2, weight="bold", color=c, va="top")
    tx.text(0.024, y - 0.040, body, fontsize=8.3, va="top", color="#333333",
            linespacing=1.68)
    y -= 0.183

tx.plot([0, 0.97], [0.225, 0.225], color="#D5D5D5", lw=0.9,
        transform=tx.transAxes)
tx.text(0.0, 0.208,
        "为什么必须换掉 v8：v8 三源实测 IOU = 0 —— 阈值 0.1 / 1 / 10 ppm 下共存格\n"
        "全为 0，羽流质心相距 39 / 66 / 70 m。旧厂区不存在多源重叠，无法给重叠\n"
        "场景做溯源标定；且 S2 离北围墙仅 6.5 m（2 s 出域），S3 在近零风速厅内累积。",
        fontsize=8.4, va="top", color="#A33333", linespacing=1.6)

tx.text(0.0, 0.128,
        "几何真源   worlds/chemical_plant_v9.world\n"
        "生成器     scripts/v9/gen_world_v9.py（含体积重叠 / 源点自检）\n"
        "风场       (1,1,0) 4.0 m/s，z0 = 0.02，Uref @ 10 m\n"
        "体元       1 m（GADEN 100×100×30 = 300 k）｜最高结构 12 m\n"
        "状态       几何自检通过；CFD 未跑 —— 阈值为设计目标，待 v9 算例确认",
        fontsize=7.8, va="top", color="#6E6E6E", linespacing=1.65)

fig.savefig(OUT, facecolor="white")
print("saved", OUT)
