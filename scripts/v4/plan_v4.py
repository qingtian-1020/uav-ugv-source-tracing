#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v4 厂区平面图（严格按 worlds/v4_geometry.json 的碰撞体 bbox/prims 绘制，不手绘、不猜）

输出
  plan_v4.png            纯设施平面图（尺寸 + 坐标网格 + 设备编号 + 图例）
  plan_v4_plume.png      同一平面 + GADEN 羽流覆盖（末帧 t = 704 s，z = 0.5 m 层）+ 采样点
  plan_v4_paper.png      期刊风格黑白版（灰阶 + 线型区分），便于直接进报告

坐标：ENU，原点在厂区几何中心；X 东、Y 北，单位 m。
地面 100 x 80 m（x -50..50, y -40..40），与 GADEN 网格 120x80x30 @1 m 完全同域。
"""
import json
import os
import struct
import zlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as _fm
import numpy as np
from matplotlib.patches import Circle, Rectangle, FancyArrow, Polygon
from matplotlib.lines import Line2D

# 中文字体：WSL 里没有系统中文包，从 /mnt/c/Windows/Fonts 拷到 ~/.fonts 后必须
# 显式 addfont 进 matplotlib 的 fontManager，光靠 fc-cache 不会进它的 ttflist。
for _p in ("~/.fonts/msyh.ttc", "~/.fonts/simhei.ttf"):
    _p = os.path.expanduser(_p)
    if os.path.exists(_p):
        try:
            _fm.fontManager.addfont(_p)
        except Exception as _e:
            print("font skip", _p, _e)

plt.rcParams["font.family"] = "sans-serif"
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

GEO = os.path.expanduser("~/uav_dog_plume/worlds/v4_geometry.json")
OUT = os.path.expanduser("~/uav_dog_plume/paraview_v4")
RES = os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_v4/environment_configurations/"
    "config1/simulations/sim_v4_nh3/result")
X0, Y0, NX, NY, NZ = -50.0, -40.0, 120, 80, 30

C_WALL = "#3c4043"
C_SHELL = "#5f6368"
C_FLOOR = "#d7dbe0"
C_TANK = "#9aa0a6"
C_DECK = "#8d99ae"
C_SRC = "#c62828"
C_BOT = "#1565c0"


# ---------------------------------------------------------------- geometry
def load():
    return json.load(open(GEO, encoding="utf-8"))


def boxes(g, name):
    for o in g["obstacles"]:
        if o["name"] == name:
            return [p for p in o["prims"] if p["kind"] == "box"]
    return []


def cyls(g, name):
    for o in g["obstacles"]:
        if o["name"] == name:
            return [p for p in o["prims"] if p["kind"] == "cylinder"]
    return []


def rect(ax, p, fc, ec=None, lw=0.6, z=3, alpha=1.0, hatch=None, ls="-"):
    cx, cy, _ = p["c"]
    sx, sy, _ = p["size"]
    ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, facecolor=fc,
                           edgecolor=ec if ec else fc, lw=lw, zorder=z,
                           alpha=alpha, hatch=hatch, linestyle=ls))


def base(ax, g, grid=True):
    ax.set_xlim(-53, 53)
    ax.set_ylim(-43, 46)
    ax.set_aspect("equal")
    if grid:
        ax.set_xticks(range(-50, 51, 10))
        ax.set_yticks(range(-40, 41, 10))
        ax.grid(color="#c8ccd0", lw=0.5, ls=":", zorder=0)
    ax.set_xlabel("X / m  （东 →）", fontsize=11)
    ax.set_ylabel("Y / m  （北 ↑）", fontsize=11)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


# ---------------------------------------------------------------- plan
def draw_site(ax, g, plume=None):
    # 地表
    ax.add_patch(Rectangle((-50, -40), 100, 80, facecolor="#f4f6f8",
                           edgecolor="none", zorder=1))

    # 厂区主干道（铺装面，宽 9 m，两侧三段错落围栏见下）
    ax.add_patch(Rectangle((-48, -10.5), 96, 9.0, facecolor="#e8ebee",
                           edgecolor="none", zorder=1.5))
    ax.text(11.0, -6.2, "厂区主干道  宽 9 m", fontsize=9.5,
            color="#707880", va="center", ha="center", zorder=1.6)
    # 方砖网格感
    for xx in range(-48, 49, 5):
        ax.plot([xx, xx], [-10.5, -1.5], color="#dde1e5", lw=0.5, zorder=1.55)

    # 三段错落主路围栏（高 2 m；南线西段 -36.5..-17.5、北线中段 -9.5..+9.5、
    # 南线东段 +17.5..+36.5 —— 两处 30 m 级缺口就是羽流穿行的通道）
    for p in boxes(g, "main_road_walls"):
        rect(ax, p, "#c2185b", z=6)

    # 建筑楼板（浅色填充，便于区分"内有房间"）
    for nm in ("building_A", "building_B"):
        for p in boxes(g, nm):
            rect(ax, p, C_FLOOR, z=2.0)

    # 外圈围墙（含东侧大门缺口）
    for p in boxes(g, "outer_wall"):
        rect(ax, p, C_WALL, z=6)

    # 屋顶轮廓（Gazebo/Glass 透明 0.62，平面图只画虚线，不遮室内隔墙）
    for nm in ("building_A_roof", "building_B_roof"):
        for p in boxes(g, nm):
            cx, cy, _ = p["c"]
            sx, sy, _ = p["size"]
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                   facecolor="none", edgecolor="#5a7d99",
                                   lw=1.1, ls=(0, (5, 3)), zorder=10))

    # 建筑墙体 / 隔墙
    for nm in ("building_A", "building_B"):
        for p in boxes(g, nm):
            rect(ax, p, C_SHELL, z=7)

    # 废墟
    for p in boxes(g, "ruins"):
        cx, cy, _ = p["c"]
        sx, sy, sz = p["size"]
        col = "#b0b7bd" if sz > 1.5 else "#cfd4d9"
        rect(ax, p, col, ec="#8b9298", lw=0.5, z=5)

    # 危险区（地面垫层）
    for p in boxes(g, "hazard_area"):
        rect(ax, p, "#ffe6c7", ec="#e0a458", lw=0.8, z=2.2, hatch="//")

    # 无人机赛道：门架（横梁跨度 6.3 m）+ 立柱（0.6 m 见方）
    for p in boxes(g, "uav_obstacle_course"):
        cx, cy, _ = p["c"]
        sx, sy, sz = p["size"]
        if max(sx, sy) > 3.0:          # 门架横梁
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                   facecolor="none", edgecolor="#7b1fa2",
                                   lw=1.6, ls="--", zorder=8))
        else:
            rect(ax, p, "#7b1fa2", z=8, alpha=0.75)

    # 管廊：四根立柱（0.35 m）+ 10×6 m 桥面（z 6.5）
    for p in boxes(g, "pipe_rack"):
        cx, cy, _ = p["c"]
        sx, sy, sz = p["size"]
        if max(sx, sy) > 3.0:          # 桥面
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                   facecolor="none", edgecolor=C_DECK,
                                   lw=1.4, ls=(0, (4, 2)), zorder=8))
        else:
            rect(ax, p, C_DECK, z=8)

    # 储罐 / 塔（圆）
    for nm, lab in (("reactor_tower", None), ("storage_tank_1", None),
                    ("storage_tank_2", None), ("storage_tank_3", None)):
        for p in cyls(g, nm):
            cx, cy, _ = p["c"]
            r = p["size"][0] / 2.0
            ax.add_patch(Circle((cx, cy), r, facecolor=C_TANK,
                                edgecolor="#40464b", lw=1.0, zorder=9))
            if r > 0.6:
                ax.add_patch(Circle((cx, cy), r, facecolor="none",
                                    edgecolor="#ffffff", lw=0.6,
                                    alpha=0.6, zorder=9.1))
    # 危险区中心那个小罐
    for p in cyls(g, "hazard_area"):
        cx, cy, _ = p["c"]
        r = p["size"][0] / 2.0
        ax.add_patch(Circle((cx, cy), r, facecolor="#e0a458",
                            edgecolor="#a86f1f", lw=1.0, zorder=9))

    # 羽流覆盖（可选）
    if plume is not None:
        L = plume[0]        # z = 0.5 m 层
        xs = X0 + np.arange(NX) + 0.5
        ys = Y0 + np.arange(NY) + 0.5
        lv = [0.1, 1.0, 10.0, 100.0, 800.0]
        cf = ax.contourf(xs, ys, np.clip(L, 1e-3, None), levels=lv,
                         colors=["#ffd9d9", "#ffb0b0", "#ff8080",
                                 "#f4511e", "#c62828"],
                         alpha=0.55, zorder=2.5, extend="max")
        ax.contour(xs, ys, L, levels=[0.1, 10.0, 100.0],
                   colors=["#c62828", "#b71c1c", "#7f0000"],
                   linewidths=[0.8, 1.1, 1.4], zorder=2.6)


def labels(ax, g, with_plume=False):
    # 建筑名放在建筑外侧上方，用引线指到屋面，避免压在隔墙上
    for nm, xy, xytext, txt in (
        ("A", (-28, 25.4), (-28, 30.2), "厂房 A   22.0 × 18.7 m   H 7.5"),
        ("B", (22, 32.4), (22, 33.2), "厂房 B   24.4 × 24.4 m   H 7.5"),
    ):
        ax.annotate("", xy=xy, xytext=xytext,
                    arrowprops=dict(arrowstyle="-", color="#5f6368", lw=0.8,
                                    shrinkA=0, shrinkB=0), zorder=12)
        ax.text(xytext[0], xytext[1] + 0.9, txt, fontsize=9, color="#202124",
                ha="center", va="bottom", zorder=12)

    # 直接贴在构件旁、只画一小段引线的标签（避开四周已被长引线占用的区域）
    for xy, anc, s in (((8.0, -26.4), (8.0, -24.2), "反应塔  r 2.0  H 16"),
                       ((-27.5, -16.4), (-27.5, -18.7),
                        "危险区  8 × 6 m  ·  小罐 r1.2 H3.4"),
                       ((-35.0, -35.5), (-35.5, -32.9), "废墟")):
        # 引线从文字靠近构件的那一侧出发（构件在上方就向上引，在下方就向下引），
        # 统一写 +1.1 会让"危险区"这条从文字顶上去，指向空气。
        dy = 1.1 if anc[1] > xy[1] else -1.1
        ax.plot([xy[0], anc[0]], [xy[1] + dy, anc[1]], color="#5f6368",
                lw=0.8, zorder=12)
        ax.text(xy[0], xy[1], s, fontsize=8.5, color="#202124", ha="center",
                va="center", zorder=13,
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#dadce0",
                          lw=0.6, alpha=0.9))

    ann = [
        ((22.0, -25.2), (23.0, -32.0), "罐 1\nr 2.0  H 5"),
        ((32.0, -25.0), (32.5, -32.0), "罐 2\nr 1.7  H 4.2"),
        ((42.0, -24.7), (43.0, -32.0), "罐 3\nr 1.4  H 3.4"),
        ((13.8, 4.0), (3.0, 5.0), "管廊  10 × 6 m\ndeck +6.5 m"),
        ((-6.0, -16.9), (-16.0, -12.6), "无人机门架 / 竖杆"),
        ((48.0, 1.0), (42.5, 8.4), "东门  y ±2"),
    ]
    for (xy, xytext, s) in ann:
        if not s:
            continue
        ax.annotate(s, xy=xy, xytext=xytext, fontsize=8.5, color="#202124",
                    ha="center", va="center", zorder=13,
                    arrowprops=dict(arrowstyle="-", color="#5f6368", lw=0.8,
                                    shrinkA=2, shrinkB=2),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white",
                              ec="#dadce0", lw=0.6, alpha=0.9))

    # 源 + 机器狗 + 无人机起点
    ax.plot(22.0, -19.5, marker="*", ms=17, mfc=C_SRC, mec="white", mew=0.8,
            zorder=15)
    ax.annotate("NH$ 泄漏源  (22.5, −19.5, 0.5 m)\n罐 1 罐壁底部法兰 · 连续源"
                " 110 fil/s · 100 ppm",
                xy=(22.5, -19.5), xytext=(30.5, -14.2), fontsize=8.6,
                color=C_SRC, ha="center", va="center", zorder=15, weight="bold",
                arrowprops=dict(arrowstyle="-|>", color=C_SRC, lw=1.4,
                                shrinkA=2, shrinkB=6),
                bbox=dict(boxstyle="round,pad=0.3", fc="#fff5f5",
                          ec=C_SRC, lw=0.9))

    ax.plot(-4, -6, marker="o", ms=9, mfc=C_BOT, mec="white", mew=1.0, zorder=15)
    ax.plot(-8, -8, marker="^", ms=10, mfc="#2e7d32", mec="white", mew=0.9,
            zorder=15)
    ax.plot(0, -4, marker="^", ms=10, mfc="#66bb6a", mec="white", mew=0.9,
            zorder=15)
    ax.annotate("B2 狗  (−4, −6)", xy=(-4, -6), xytext=(-16.5, -4.2),
                fontsize=8.5, color=C_BOT, va="center", ha="center", zorder=15,
                arrowprops=dict(arrowstyle="-", color=C_BOT, lw=0.8, shrinkA=2,
                                shrinkB=4),
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#dadce0",
                          lw=0.5))
    ax.annotate("UAV-A (−8, −8)     UAV-B (0, −4)", xy=(-8, -8),
                xytext=(4.0, -15.2), fontsize=8.5, color="#2e7d32",
                ha="center", va="center", zorder=15,
                arrowprops=dict(arrowstyle="-", color="#2e7d32", lw=0.8,
                                shrinkA=2, shrinkB=4),
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#dadce0",
                          lw=0.5))

    # 指北针 + 比例尺
    ax.add_patch(FancyArrow(46.5, 33.0, 0, 5.0, width=0.6, head_width=2.2,
                            head_length=2.0, color="#202124", zorder=16,
                            length_includes_head=True))
    ax.text(46.5, 39.4, "N", fontsize=12, weight="bold", ha="center", zorder=16)
    ax.plot([36, 46], [-38.6, -38.6], color="#202124", lw=3, zorder=16,
            solid_capstyle="butt")
    for xx in (36, 41, 46):
        ax.plot([xx, xx], [-38.6, -37.5], color="#202124", lw=1.2, zorder=16)
    ax.text(41, -37.1, "10 m", fontsize=9, ha="center", zorder=16)

    # 风向（v4 边界条件：东南风 135 度，flowDir (-1 1 0)，即吹向西北，4.0 m/s @10 m）
    ax.add_patch(FancyArrow(-36.0, 26.8, -5.6, 5.6, width=0.55,
                            head_width=2.0, head_length=1.8, color="#0288d1",
                            zorder=16, length_includes_head=True))
    ax.text(-43.0, 35.9, "来流 4.0 m/s\n东南风 135°", fontsize=8.0,
            color="#0288d1", ha="center", va="center", zorder=16,
            linespacing=1.35)


def legend(ax, with_plume=False):
    h = [
        Line2D([], [], color=C_WALL, lw=3, label="围墙 / 隔墙"),
        Line2D([], [], color="#c2185b", lw=2.4, label="主路围栏（三段 19 m，高 2 m）"),
        Line2D([], [], marker="s", ls="", mfc=C_FLOOR, mec=C_SHELL,
               label="厂房楼板"),
        Line2D([], [], marker="o", ls="", mfc=C_TANK, mec="#40464b",
               label="储罐 / 反应塔"),
        Line2D([], [], color=C_DECK, lw=1.4, ls=(0, (4, 2)), label="管廊桥面"),
        Line2D([], [], color="#5a7d99", lw=1.1, ls=(0, (5, 3)),
               label="厂房屋顶（透明玻璃 7.6 m）"),
        Line2D([], [], marker="*", ls="", ms=13, mfc=C_SRC, mec="white",
               label="NH$ 泄漏源"),
        Line2D([], [], marker="o", ls="", ms=8, mfc=C_BOT, mec="white",
               label="Go2 起点"),
        Line2D([], [], marker="^", ls="", ms=8, mfc="#2e7d32", mec="white",
               label="无人机起点"),
    ]
    if with_plume:
        h += [Line2D([], [], color="#c62828", lw=1.2, label="0.1 ppm 等值线"),
              Line2D([], [], color="#7f0000", lw=1.4, label="100 ppm 等值线")]
    ax.legend(handles=h, loc="upper left", bbox_to_anchor=(1.01, 1.0),
              fontsize=8.5, framealpha=0.95, ncol=1, borderpad=0.7,
              labelspacing=0.55)


# ---------------------------------------------------------------- field
def decode(path):
    """GADEN result: header(13B magic+mode) + uint64 len + zlib body, float32 tail.

    The Environment vector is coordsToIndices order, i.e. **x fastest**:
        r = ix + NX*(iy + NY*iz)      -> reshape(NZ, NY, NX)
    Do NOT copy the wind-CSV order (there z is fastest) into this file: the two
    use different layouts, and getting it wrong scatters the plume into
    isolated diamonds across the whole domain instead of one streak.
    """
    raw = open(path, "rb").read()
    mode = raw[13]
    buf = zlib.decompress(raw[22:]) if mode == 1 else raw[22:]
    off = len(buf) - NX * NY * NZ * 4 - 8
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)


def main():
    os.makedirs(OUT, exist_ok=True)
    g = load()

    # ---- 图 1：纯平面图
    fig, ax = plt.subplots(figsize=(13.0, 10.2))
    base(ax, g)
    draw_site(ax, g)
    labels(ax, g)
    legend(ax)
    ax.set_title("chemical_plant_v4 厂区平面图   （地面 100 × 80 m，坐标 = Gazebo ENU；"
                 "构件取自 worlds/v4_geometry.json 碰撞体）",
                 fontsize=12.5, pad=10)
    fig.savefig(os.path.join(OUT, "plan_v4.png"), dpi=200, facecolor="white",
                bbox_inches="tight")
    fig.savefig(os.path.join(OUT, "plan_v4.svg"), facecolor="white",
                bbox_inches="tight")          # 矢量版，进 Word/PPT 不糊
    plt.close(fig)

    # ---- 图 2：平面 + 羽流
    files = sorted(os.listdir(RES), key=lambda s: int(s.split("_")[1]))
    A = decode(os.path.join(RES, files[-1]))
    t = int(files[-1].split("_")[1]) * 2
    fig, ax = plt.subplots(figsize=(13.0, 10.2))
    base(ax, g)
    draw_site(ax, g, plume=A)
    labels(ax, g, with_plume=True)
    legend(ax, with_plume=True)
    ax.set_title("chemical_plant_v4 平面图 + GADEN 扩散覆盖   "
                 "t = %d s，z = 0.5 m 层（狗鼻子高度）" % t,
                 fontsize=12.5, pad=10)
    fig.text(0.012, 0.012,
             "等值线按 0.1 / 1 / 10 / 100 / 800 ppm 分档；风场为 OpenFOAM 稳态 RANS"
             "（东南风 135°，4.0 m/s @10 m）；源为罐 1 罐壁 NH$_3$ 连续释放",
             fontsize=7.8, color="#5f6368", va="bottom")
    fig.savefig(os.path.join(OUT, "plan_v4_plume.png"), dpi=200,
                facecolor="white", bbox_inches="tight")
    plt.close(fig)

    # ---- 图 3：灰阶报告版（换调色板重绘，不靠事后改 patch）
    global C_WALL, C_SHELL, C_FLOOR, C_TANK, C_DECK, C_SRC, C_BOT
    save = (C_WALL, C_SHELL, C_FLOOR, C_TANK, C_DECK, C_SRC, C_BOT)
    C_WALL, C_SHELL, C_FLOOR, C_TANK = "#212121", "#424242", "#f1f1f1", "#9e9e9e"
    C_DECK, C_SRC, C_BOT = "#616161", "#212121", "#212121"
    fig, ax = plt.subplots(figsize=(11.2, 8.8))
    base(ax, g)
    draw_site(ax, g)
    C_WALL, C_SHELL, C_FLOOR, C_TANK, C_DECK, C_SRC, C_BOT = save
    ax.contour(X0 + np.arange(NX) + 0.5, Y0 + np.arange(NY) + 0.5, A[0],
               levels=[0.1, 10.0, 100.0],
               colors=["#9e9e9e", "#616161", "#212121"],
               linewidths=[0.7, 1.0, 1.3], linestyles=["-", "-", "--"])
    labels(ax, g, with_plume=True)
    ax.set_title("Fig.  chemical_plant_v4 site plan and NH$_3$ plume footprint "
                 "(t = %d s, z = 0.5 m)" % t, fontsize=12, pad=8)
    fig.savefig(os.path.join(OUT, "plan_v4_paper.png"), dpi=300,
                facecolor="white", bbox_inches="tight")
    plt.close(fig)

    # ---- CSV：构件清单（供报告引用）
    with open(os.path.join(OUT, "plan_v4_objects.csv"), "w", encoding="utf-8") as f:
        f.write("name,footprint_x0,footprint_x1,footprint_y0,footprint_y1,"
                "height_m,n_prims\n")
        for o in g["obstacles"]:
            b = o["bbox"]
            f.write("%s,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n"
                    % (o["name"], b[0], b[1], b[2], b[3], b[5], len(o["prims"])))
    print("done ->", OUT)


if __name__ == "__main__":
    main()
