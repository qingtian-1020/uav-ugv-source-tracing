#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_world_v11.py -- chemical_plant_v11 几何生成器（唯一几何真源）

v10 的两个问题（用户 2026-11-14 指出）：
  1. 车间只有 3 个大开间，功能分区不清，"多房间"名不副实；
  2. 罐区三个源都浮在围堰内的地面上，没有一个真正落在储罐本体上，
     且 5 座储罐全是立式，缺少卧式罐。

v11 的改法：
  A. 合成车间改为 6 房间 + 中央走廊（R1 反应 / R2 分离 / R3 控制 /
     R4 精制 / R5 压缩机房 / R6 配电分析），泄漏路径是
     R1 --门--> 走廊 --门--> R4 --卷帘门--> 室外，两次收缩 + 8 m 走廊。
  B. 罐区改为 4 立式 + 1 卧式（HX-1 轴向沿 x，卧在支座上），
     围堰东北角开 L 形泄放口（东墙 y18-24.2 + 北墙 x45-51.2）。
  C. 气体源贴到储罐本体表面：
       S2 立式罐 T2 东侧罐壁底部法兰 (37.0, 8.0, 0.65)  —— 距罐轴心 3.00 m = R
       S3 卧式罐 HX-1 东封头法兰   (48.5,13.5, 2.40)  —— 在封头平面上
     距地高度 0.65 / 2.40 m，一个贴地积聚、一个侧向射流，机理不再雷同。

风轴约束不变：三源 x-y = 31.5 / 29.0 / 35.0，极差 6 m，
45 度主导风下才可能在下游合成一条羽流（v8 极差 >8 m 时实测 IOU = 0）。

场地 125 x 80 = 10 000 m2；x 东 / y 北 / z 上；主导风 SW 4.0 m/s。
用法：python3 gen_world_v11.py chemical_plant_v11.world
"""
import math
import sys

W_SITE, H_SITE = 125.0, 80.0
H_FENCE, T_FENCE = 2.2, 0.5

B = []
CYLS = []    # (name, cx, cy, r, z0, z1)              立式
HCYLS = []   # (name, cx, cy, cz, r, L, axis)         卧式


def add(name, cat, x0, x1, y0, y1, z0, z1, mat="Gazebo/Grey"):
    if x1 <= x0 or y1 <= y0 or z1 <= z0:
        raise SystemExit("BAD BOX %s" % name)
    B.append((name, cat, (x0, x1, y0, y1, z0, z1), mat))


def cyl(name, cx, cy, r, z0, z1):
    CYLS.append((name, cx, cy, r, z0, z1))


def hcyl(name, cx, cy, cz, r, L, axis):
    HCYLS.append((name, cx, cy, cz, r, L, axis))


# ===================== 围墙（南门 x44-52 / 东门 y30-36） =====================
add("fence_S_1", "fence", 0, 44, 0, 0.5, 0, H_FENCE)
add("fence_S_2", "fence", 52, 125, 0, 0.5, 0, H_FENCE)
add("fence_N",   "fence", 0, 125, 79.5, 80, 0, H_FENCE)
add("fence_W",   "fence", 0, 0.5, 0.5, 79.5, 0, H_FENCE)
add("fence_E_1", "fence", 124.5, 125, 0.5, 30, 0, H_FENCE)
add("fence_E_2", "fence", 124.5, 125, 36, 79.5, 0, H_FENCE)

# ============ ① 储运区：围堰 H1.2，东北角 L 形泄放口 ============
add("dike_S", "dike", 18, 52, 3.0, 3.8, 0, 1.2, "Gazebo/DarkGrey")
add("dike_W", "dike", 18, 18.8, 3.8, 24.2, 0, 1.2, "Gazebo/DarkGrey")
add("dike_E", "dike", 51.2, 52, 3.8, 18.0, 0, 1.2, "Gazebo/DarkGrey")   # 缺口 y18-24.2
add("dike_N", "dike", 18, 45.0, 24.2, 25.0, 0, 1.2, "Gazebo/DarkGrey")  # 缺口 x45-51.2

# 4 立式储罐 R3.0 H7.0
cyl("tank_T1", 23.0,  8.0, 3.0, 0.0, 7.0)
cyl("tank_T2", 34.0,  8.0, 3.0, 0.0, 7.0)
cyl("tank_T3", 23.0, 19.0, 3.0, 0.0, 7.0)
cyl("tank_T4", 34.0, 19.0, 3.0, 0.0, 7.0)
# 1 卧式储罐：轴向 x，L10.0 R1.8，支座 4 个
hcyl("tank_HX1", 43.5, 13.5, 2.4, 1.8, 10.0, "x")
for i, sx_ in enumerate((39.0, 41.8, 45.2, 48.0)):
    add("hx1_saddle_%d" % i, "tank", sx_ - 0.35, sx_ + 0.35, 12.1, 14.9,
        0.0, 0.55, "Gazebo/DarkGrey")

# ============ ② 生产区：合成车间 H7.2，6 房间 + 中央走廊 ============
# 外轮廓 x54-78 / y22-46，墙厚 1.0
add("ws_S_1", "hall", 54.0, 56.5, 22, 23, 0, 7.2, "Gazebo/Blue")   # 物流门 56.5-62.5
add("ws_S_2", "hall", 62.5, 66.5, 22, 23, 0, 7.2, "Gazebo/Blue")   # 次门 66.5-70.5
add("ws_S_3", "hall", 70.5, 78.0, 22, 23, 0, 7.2, "Gazebo/Blue")
add("ws_W",   "hall", 54, 55, 23, 45, 0, 7.2, "Gazebo/Blue")
add("ws_E_1", "hall", 77, 78, 23, 40, 0, 7.2, "Gazebo/Blue")       # 东门 40-44
add("ws_E_2", "hall", 77, 78, 44, 45, 0, 7.2, "Gazebo/Blue")
add("ws_N_1", "hall", 54.0, 58.0, 45, 46, 0, 7.2, "Gazebo/Blue")   # 卷帘门 58-64
add("ws_N_2", "hall", 64.0, 66.5, 45, 46, 0, 7.2, "Gazebo/Blue")   # 副门 66.5-70.5
add("ws_N_3", "hall", 70.5, 78.0, 45, 46, 0, 7.2, "Gazebo/Blue")

# 走廊南墙 y32.5-33.5（R1 门 61-64 / R2 门 66.5-69.5 / R3 门 73-76）
add("ws_cs_a", "hall", 55.0, 61.0, 32.5, 33.5, 0, 7.2, "Gazebo/Blue")
add("ws_cs_b", "hall", 64.0, 66.5, 32.5, 33.5, 0, 7.2, "Gazebo/Blue")
add("ws_cs_c", "hall", 69.5, 73.0, 32.5, 33.5, 0, 7.2, "Gazebo/Blue")
add("ws_cs_d", "hall", 76.0, 77.0, 32.5, 33.5, 0, 7.2, "Gazebo/Blue")
# 走廊北墙 y37.5-38.5
add("ws_cn_a", "hall", 55.0, 61.0, 37.5, 38.5, 0, 7.2, "Gazebo/Blue")
add("ws_cn_b", "hall", 64.0, 66.5, 37.5, 38.5, 0, 7.2, "Gazebo/Blue")
add("ws_cn_c", "hall", 69.5, 73.0, 37.5, 38.5, 0, 7.2, "Gazebo/Blue")
add("ws_cn_d", "hall", 76.0, 77.0, 37.5, 38.5, 0, 7.2, "Gazebo/Blue")
# 南排竖隔墙 x64.5-65.5 / x71-72（门 y24.5-27.5）
add("ws_v1_a", "hall", 64.5, 65.5, 23.0, 24.5, 0, 7.2, "Gazebo/Blue")
add("ws_v1_b", "hall", 64.5, 65.5, 27.5, 32.5, 0, 7.2, "Gazebo/Blue")
add("ws_v2_a", "hall", 71.0, 72.0, 23.0, 24.5, 0, 7.2, "Gazebo/Blue")
add("ws_v2_b", "hall", 71.0, 72.0, 27.5, 32.5, 0, 7.2, "Gazebo/Blue")
# 北排竖隔墙（门 y41.5-44.5）
add("ws_v3_a", "hall", 64.5, 65.5, 38.5, 41.5, 0, 7.2, "Gazebo/Blue")
add("ws_v3_b", "hall", 64.5, 65.5, 44.5, 45.0, 0, 7.2, "Gazebo/Blue")
add("ws_v4_a", "hall", 71.0, 72.0, 38.5, 41.5, 0, 7.2, "Gazebo/Blue")
add("ws_v4_b", "hall", 71.0, 72.0, 44.5, 45.0, 0, 7.2, "Gazebo/Blue")

# ============ ③ 装置区：管廊 + 泵区罩棚 + 精制塔 + 换热器 ============
add("rack_deck", "unit", 82, 104, 48.0, 49.5, 4.6, 5.8, "Gazebo/Red")
add("rack_c1",   "unit", 84.0, 85.2, 48.0, 49.5, 0, 4.6, "Gazebo/Red")
add("rack_c2",   "unit", 92.0, 93.2, 48.0, 49.5, 0, 4.6, "Gazebo/Red")
add("rack_c3",   "unit", 100.0, 101.2, 48.0, 49.5, 0, 4.6, "Gazebo/Red")
add("shed_roof", "unit", 84, 96, 54, 64, 3.2, 3.6, "Gazebo/Red")
add("shed_S_1",  "unit", 84, 87, 54, 55, 0, 3.2, "Gazebo/Red")     # 进风口 87-93
add("shed_S_2",  "unit", 93, 96, 54, 55, 0, 3.2, "Gazebo/Red")
add("shed_W",    "unit", 84, 85, 55, 64, 0, 3.2, "Gazebo/Red")
add("V1_column", "unit", 98, 102, 56, 60, 0, 12.0, "Gazebo/Red")
add("exchanger", "unit", 88, 94, 42.5, 45.5, 0, 3.6, "Gazebo/Red")

# ============ ④ 东端：12 m 塔组 D + 防爆墙 ============
add("D_cols", "east", 100, 108, 66, 76, 0, 12.0, "Gazebo/Red")
add("bw_W2",  "east", 112, 113.2, 54, 74, 0, 6.0, "Gazebo/Grey")
cyl("flare", 120.0, 68.0, 1.2, 0.0, 12.0)

# ============ ⑤ 公用工程 / 办公 / 仓储 ============
add("office",  "other", 4, 26, 42, 62, 0, 9.0, "Gazebo/Grey")      # 办公楼（上风向）
add("lab",     "other", 4, 14, 64, 74, 0, 4.5, "Gazebo/Grey")      # 化验室
add("cw",      "other", 6, 16, 8, 22, 0, 4.5, "Gazebo/Grey")       # 循环水站
add("load_arm", "other", 4, 16, 26, 34, 0, 4.5, "Gazebo/Grey")     # 装卸鹤管棚
add("guard",   "other", 54, 60, 1, 5, 0, 3.0, "Gazebo/Grey")       # 门卫
add("power",   "other", 86, 94, 26, 36, 0, 5.0, "Gazebo/Grey")     # 配电室
add("comp",    "other", 96, 104, 30, 38, 0, 4.5, "Gazebo/Grey")    # 空压站
add("wh_prod", "other", 88, 118, 4, 24, 0, 8.0, "Gazebo/Blue")     # 成品仓库
add("wh_waste", "other", 108, 120, 32, 40, 0, 4.5, "Gazebo/Grey")  # 危废暂存

# ===================== 气体源（贴储罐本体 / 室内） =====================
# name, x, y, z, species, rate, mechanism, rgb, anchor
SOURCES = [
    ("S1_H2S_room", 58.5, 27.0, 1.00, "H2S", 130,
     "车间 R1 反应釜地漏：R1→走廊→R4→卷帘门", "1.00 0.15 0.15", None),
    ("S2_SO2_T2shell", 34.0, 5.0, 0.65, "SO2", 70,
     "立式罐 T2 南罐壁底部法兰：围堰内贴地积聚，东北角越堰", "0.15 0.80 0.30", "tank_T2"),
    ("S3_NH3_HX1shell", 43.5, 11.7, 2.40, "NH3", 90,
     "卧式罐 HX-1 南侧罐壁中部接管：2.4 m 侧向射流，轻气抬升", "0.15 0.40 1.00", "tank_HX1"),
]

# ===================== 车间房间（供详图使用） =====================
ROOMS = [
    ("R1", "反应间",   55.0, 64.5, 23.0, 32.5, "主反应釜 / 滴加 / 取样", "#C9D8EC"),
    ("R2", "分离间",   65.5, 71.0, 23.0, 32.5, "离心 / 分液 / 中间罐",   "#D5DFEA"),
    ("R3", "控制室",   72.0, 77.0, 23.0, 32.5, "正压通风 / DCS / 人员",  "#E3E9F0"),
    ("R4", "精制间",   55.0, 64.5, 38.5, 45.0, "精馏 / 脱轻 / 成品暂存", "#C9D8EC"),
    ("R5", "压缩机房", 65.5, 71.0, 38.5, 45.0, "循环氢压缩 / 缓冲罐",   "#D5DFEA"),
    ("R6", "配电分析", 72.0, 77.0, 38.5, 45.0, "低压配电 / 在线分析",   "#E3E9F0"),
    ("COR", "中央走廊", 55.0, 77.0, 33.5, 37.5, "4 m 宽 / 兼作事故排风通道", "#F2EFE6"),
]

# ===================== 功能分区（虚线框 + 分区名） =====================
ZONES = [
    ("① 储运区",   18, 52, 3, 25),
    ("② 生产区",   54, 78, 22, 46),
    ("③ 装置区",   82, 108, 42, 76),
    ("④ 公用工程", 4, 20, 6, 36),
    ("⑤ 办公辅助", 4, 26, 40, 76),
    ("⑥ 仓储区",   86, 120, 2, 41),
]

# ===================== 标注表：num, 名称, 功能, 尺寸 =====================
LABELS = [
    (1,  "原料罐区",   "4 立式 + 1 卧式；围堰 H1.2；东北角 L 形泄放口", "34×22 m · H7.0", "tank_zone"),
    (2,  "合成车间",   "6 房间 + 中央走廊；R1 为泄漏源室",             "24×24 m · H7.2", "ws"),
    (3,  "泵区罩棚",   "输送泵组 / 半开敞，南墙 6 m 进风口",           "12×10 m · H3.6", "unit"),
    (4,  "跨路管廊",   "工艺管线 / 电缆桥架，与车间北墙夹出缩颈",       "22×1.5 m · H5.8", "unit"),
    (5,  "精制塔 V1",  "板式塔 / 12 m 高，正对输运轴",                  "4×4 m · H12", "unit"),
    (6,  "塔组 D",     "尾气吸收 + 放空，12 m，劈分下游射流",           "8×10 m · H12", "unit"),
    (7,  "成品仓库",   "包装 / 暂存 / 装车月台",                        "30×20 m · H8.0", "other"),
    (8,  "配电室",     "10 kV 变配电 / 柴油发电机",                     "8×10 m · H5.0", "other"),
    (9,  "空压站",     "仪表风 / 氮气缓冲",                            "8×8 m · H4.5", "other"),
    (10, "循环水站",   "冷却塔 / 循环泵组（上风向，不干扰羽流）",       "10×14 m · H4.5", "other"),
    (11, "装卸鹤管棚", "汽车装卸 / 氮封回收",                           "12×8 m · H4.5", "other"),
    (12, "办公楼",     "生产调度 / 中控 / 交接班（全年上风向）",        "22×20 m · H9.0", "other"),
    (13, "化验室",     "气体检测标定 / 取样分析",                       "10×10 m · H4.5", "other"),
    (14, "门卫",       "人员车辆门禁 / 应急集合点",                     "6×4 m · H3.0", "other"),
    (15, "危废暂存",   "危废分类暂存 / 防渗托盘",                       "12×8 m · H4.5", "other"),
    (16, "火炬",       "事故放空燃烧，12 m 塔架",                       "R1.2 · H12", "other"),
]

DECOR = [
    ("road_main", 62.0, 50.0, 0.03, "90 8 0.02"),
    ("road_west", 30.0, 40.0, 0.03, "5 36 0.02"),
    ("uav_pad", 62.0, 9.0, 0.05, "3 3 0.02"),
]


# ======================= 自检 =======================


def _aabb(o):
    if o[0] == "box":
        return o[1][2]
    if o[0] == "cyl":
        nm, cx, cy, r, z0, z1 = o[1]
        return (cx - r, cx + r, cy - r, cy + r, z0, z1)
    nm, cx, cy, cz, r, L, ax = o[1]
    if ax == "x":
        return (cx - L / 2, cx + L / 2, cy - r, cy + r, cz - r, cz + r)
    return (cx - r, cx + r, cy - L / 2, cy + L / 2, cz - r, cz + r)


def selfcheck():
    errs = []
    obs = [("box", b) for b in B] + [("cyl", c) for c in CYLS] + [("hcyl", c) for c in HCYLS]
    boxes = [_aabb(o) for o in obs]
    names = [o[1][0] for o in obs]

    # 1) 体积重叠（按 AABB 保守判定；圆柱按外接盒，会报"假重叠"，人工确认）
    for i in range(len(obs)):
        for j in range(i + 1, len(obs)):
            a, b = boxes[i], boxes[j]
            ox = min(a[1], b[1]) - max(a[0], b[0])
            oy = min(a[3], b[3]) - max(a[2], b[2])
            oz = min(a[5], b[5]) - max(a[4], b[4])
            if ox > 1e-9 and oy > 1e-9 and oz > 1e-9:
                errs.append("VOLUME OVERLAP %s <-> %s (%.2f m3)" % (names[i], names[j], ox * oy * oz))

    # 2) 源必须贴在所声明的储罐本体表面
    tank = {}
    for c in CYLS:
        tank[c[0]] = c
    for h in HCYLS:
        tank[h[0]] = h
    for nm, x, y, z, sp, rate, mech, rgb, anchor in SOURCES:
        if anchor is None:
            continue
        t = tank.get(anchor)
        if t is None:
            errs.append("SOURCE %s anchor %s not found" % (nm, anchor))
            continue
        if len(t) == 6:   # 立式：罐壁（径向=R）或顶盖
            _, cx, cy, r, z0, z1 = t
            d = math.hypot(x - cx, y - cy)
            on_side = abs(d - r) < 0.05 and z0 <= z <= z1
            on_top = abs(z - z1) < 0.05 and d <= r + 1e-6
            if not (on_side or on_top):
                errs.append("SOURCE %s not on surface of %s (radial %.3f / R %.3f, z %.2f)"
                            % (nm, anchor, d, r, z))
        else:             # 卧式：罐壁（径向=R，轴向在长度内）或封头
            _, cx, cy, cz, r, L, ax = t
            if ax == "x":
                along = abs(x - cx)
                rad = math.hypot(y - cy, z - cz)
            else:
                along = abs(y - cy)
                rad = math.hypot(x - cx, z - cz)
            on_side = abs(rad - r) < 0.05 and along <= L / 2 + 1e-6
            on_head = abs(along - L / 2) < 0.05 and rad <= r + 1e-6
            if not (on_side or on_head):
                errs.append("SOURCE %s not on surface of %s (radial %.3f / R %.3f, along %.2f / %.2f)"
                            % (nm, anchor, rad, r, along, L / 2))

    # 3) 源不能钻进任何实体
    for nm, x, y, z, sp, rate, mech, rgb, anchor in SOURCES:
        for b in B:
            bb = b[2]
            cx = min(max(x, bb[0]), bb[1])
            cy = min(max(y, bb[2]), bb[3])
            cz = min(max(z, bb[4]), bb[5])
            d = math.sqrt((x - cx) ** 2 + (y - cy) ** 2 + (z - cz) ** 2)
            if d < 0.4:
                errs.append("SOURCE %s inside/near %s (%.2f m)" % (nm, b[0], d))

    # 4) 开口净宽
    doors = [("车间物流门", 56.5, 62.5), ("车间次门", 66.5, 70.5), ("卷帘门", 58, 64),
             ("车间副门", 66.5, 70.5), ("车间东门", 40, 44), ("R1 门", 61, 64),
             ("R2 门", 66.5, 69.5), ("R3 门", 73, 76), ("R4 门", 61, 64),
             ("罩棚进风口", 87, 93), ("南大门", 44, 52), ("东门", 30, 36),
             ("围堰东缺口", 18, 24.2), ("围堰北缺口", 45, 51.2)]
    for nm, a, b in doors:
        if b - a < 3.0:
            errs.append("OPENING %s too narrow (%.1f m)" % (nm, b - a))

    # 5) 风轴一致性
    diag = [(s[0], s[1] - s[2]) for s in SOURCES]
    spread = max(d for _, d in diag) - min(d for _, d in diag)
    if spread > 8.0:
        errs.append("SOURCES off wind axis: x-y spread %.1f m > 8 m" % spread)

    return errs, diag, spread


HEADER = """<?xml version="1.0" ?>
<!--
================================================================================
 chemical_plant_v11.world      Gazebo (SDF 1.6)   —— 125 m x 80 m = 10 000 m2
 ==========================================================================
 v11 相对 v10 的三处结构改动
   A 合成车间：3 大开间 -> 6 房间 + 4 m 中央走廊（R1..R6）
     泄漏路径 R1 →(3 m 门)→ 走廊 →(3 m 门)→ R4 →(6 m 卷帘门)→ 室外
     两次收缩 + 8 m 走廊，室内滞留时间显著增加（捕获效应）
   B 罐区：4 立式 + 1 卧式（HX-1 轴向沿 x，卧在 4 个支座上）
     围堰东北角开 L 形泄放口（东墙 y18-24.2 + 北墙 x45-51.2）
   C 源贴储罐本体：
     S2 立式罐 T2 东罐壁底部法兰 (37.0, 8.0, 0.65)  距轴心 3.00 m = R
     S3 卧式罐 HX-1 东封头法兰   (48.5,13.5, 2.40)  落在封头平面
 ==========================================================================
 三个源（距地 1.00 / 0.65 / 2.40 m，密度 34 / 64 / 17，三种出口机理）
   S1 H2S 130 fil/s  车间 R1 室内      - 室内多房间串联
   S2 SO2  70 fil/s  立式罐 T2 罐壁    - 贴地重气，围堰内积聚后越堰
   S3 NH3  90 fil/s  卧式罐 HX-1 封头  - 2.4 m 侧向射流，轻气抬升
   三源 x-y = 31.5 / 29.0 / 35.0（极差 6 m），落在同一条顺风输运轴上
 ==========================================================================
 四种流动现象
   P1 多源重叠   共用 x-y~31 输运轴，罐区两源 11 m 内先合，再撞车间西墙
   P2 隧道/缩颈  车间北墙 y46 与管廊 y48 之间 2 m 夹道；R1->走廊->R4 门洞串联
   P3 羽流偏转   S2/S3 羽流撞车间西墙后由 45 度转为沿墙北行，绕角后再回 45 度
   P4 捕获       围堰(SO2 重气) + 车间 6 房间 3240 m3 + 罩棚 + D 塔与防爆墙楔形腔
 ==========================================================================
 坐标   x 东 / y 北 / z 上，原点 = 西南角；围墙内侧 0..125 / 0..80，地面 z = 0
 风场   西南风 SW，流矢 (+1,+1,0) 4.0 m/s (2.83 2.83 0)
 高度   最高结构 D / V1 / 火炬 = 12 m -> CFD 顶面建议 >= 48 m (4H)
 网格   1 m 体元（GADEN 125x80x30 = 300 k）；墙厚 1.0 m，开口均 >= 3 m
================================================================================
-->
<sdf version="1.6">
  <world name="chemical_plant_v11">

    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.72 0.82 0.92 1</background>
      <sky><clouds><speed>8</speed></clouds></sky>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 60 0 0 0</pose>
      <diffuse>0.85 0.85 0.80 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <attenuation><range>1000</range><constant>0.9</constant>
        <linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <wind><linear_velocity>2.83 2.83 0</linear_velocity></wind>

    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
      <ode><solver><type>quick</type><iters>50</iters><sor>1.3</sor></solver></ode>
    </physics>

    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>

    <gui fullscreen="0">
      <camera name="top_view">
        <pose>62 40 150 0 1.5708 0</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>
"""


def box_model(name, b, mat):
    cx, cy, cz = (b[0] + b[1]) / 2.0, (b[2] + b[3]) / 2.0, (b[4] + b[5]) / 2.0
    sx, sy, sz = b[1] - b[0], b[3] - b[2], b[5] - b[4]
    return """    <model name="%s">
      <static>true</static>
      <pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>%.3f %.3f %.3f</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>%.3f %.3f %.3f</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>%s</name>
          </script></material>
        </visual>
      </link>
    </model>
""" % (name, cx, cy, cz, sx, sy, sz, sx, sy, sz, mat)


def cyl_model(name, c):
    cx, cy, r, z0, z1 = c[1], c[2], c[3], c[4], c[5]
    h = z1 - z0
    return """    <model name="%s">
      <static>true</static>
      <pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Silver</name>
          </script></material>
        </visual>
      </link>
    </model>
""" % (name, cx, cy, z0 + h / 2.0, r, h, r, h)


def hcyl_model(name, h):
    _, cx, cy, cz, r, L, ax = h
    rpy = "0 1.5708 0" if ax == "x" else "1.5708 0 0"
    return """    <model name="%s">
      <static>true</static>
      <pose>%.3f %.3f %.3f %s</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Silver</name>
          </script></material>
        </visual>
      </link>
    </model>
""" % (name, cx, cy, cz, rpy, r, L, r, L)


def flat_model(name, x, y, z, sx, sy, rgb):
    return """    <model name="%s">
      <static>true</static>
      <pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>%.3f %.3f 0.02</size></box></geometry>
          <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse></material>
        </visual>
      </link>
    </model>
""" % (name, x, y, z, sx, sy, rgb, rgb)


def marker_model(name, x, y, z, rgb):
    return """    <model name="%s">
      <static>true</static>
      <pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><sphere><radius>0.35</radius></sphere></geometry>
          <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse></material>
        </visual>
      </link>
    </model>
""" % (name, x, y, z, rgb, rgb)


def emit(out):
    body = ["\n    <!-- ===================== 场地地坪 ===================== -->\n"]
    body.append(box_model("ground", (-25.0, 150.0, -25.0, 105.0, -0.4, 0.0), "Gazebo/DarkGrey"))

    groups = [
        ("fence", "围墙（南门 8 m / 东门 6 m）"),
        ("dike", "储运区围堰 H1.2（东北角 L 形泄放口）"),
        ("hall", "合成车间 H7.2（6 房间 + 中央走廊）"),
        ("unit", "装置区：管廊 + 泵区罩棚 + 精制塔 + 换热器"),
        ("east", "东端：12 m 塔组 D + 防爆墙"),
        ("tank", "卧式罐支座"),
        ("other", "公用工程 / 办公 / 仓储"),
    ]
    for cat, title in groups:
        body.append("\n    <!-- ===================== %s ===================== -->\n" % title)
        for n, c, b, m in B:
            if c == cat:
                body.append(box_model(n, b, m))

    body.append("\n    <!-- ===================== 立式储罐 R3.0 H7.0 ===================== -->\n")
    for c in CYLS:
        body.append(cyl_model(c[0], c))

    body.append("\n    <!-- ===================== 卧式储罐 ===================== -->\n")
    for h in HCYLS:
        body.append(hcyl_model(h[0], h))

    body.append("\n    <!-- ===================== 地坪 / 起降点（无碰撞） ===================== -->\n")
    for n, x, y, z, sz in DECOR:
        sx, sy = [float(v) for v in sz.split()[:2]]
        body.append(flat_model(n, x, y, z, sx, sy, "0.35 0.35 0.35"))

    body.append("\n    <!-- ===================== 泄漏源标记（无碰撞，贴罐体表面） ===================== -->\n")
    for n, x, y, z, sp, rate, mech, rgb, anchor in SOURCES:
        body.append(marker_model("source_" + n, x, y, z, rgb))

    body.append("\n  </world>\n</sdf>\n")
    with open(out, "w", encoding="utf-8") as f:
        f.write(HEADER + "".join(body))


def main(out):
    errs, diag, spread = selfcheck()
    emit(out)

    top = max([b[2][5] for b in B] + [c[5] for c in CYLS] + [h[3] + h[4] for h in HCYLS])
    foot = sum((b[2][1] - b[2][0]) * (b[2][3] - b[2][2]) for b in B if b[1] not in ("fence", "dike"))
    foot += sum(math.pi * c[3] ** 2 for c in CYLS)
    foot += sum(math.pi * h[4] ** 2 for h in HCYLS)

    print("# output      : %s" % out)
    print("# site        : %.0f x %.0f = %.0f m2" % (W_SITE, H_SITE, W_SITE * H_SITE))
    print("# boxes/cyls  : %d / %d  horiz: %d  sources: %d" % (len(B), len(CYLS), len(HCYLS), len(SOURCES)))
    print("# max height  : %.2f m" % top)
    print("# footprint   : %.0f m2 (%.1f%%)" % (foot, 100 * foot / (W_SITE * H_SITE)))
    print("# wind axis   :", " ".join("%s %.1f" % (n, d) for n, d in diag), " spread %.1f m" % spread)
    print("# spacing (m) : S1-S2 %.1f  S1-S3 %.1f  S2-S3 %.1f"
          % (math.dist(SOURCES[0][1:3], SOURCES[1][1:3]),
             math.dist(SOURCES[0][1:3], SOURCES[2][1:3]),
             math.dist(SOURCES[1][1:3], SOURCES[2][1:3])))

    if errs:
        print("# SELFCHECK FAILED (%d)" % len(errs))
        for e in errs[:60]:
            print("#   " + e)
        return 1
    print("# SELFCHECK OK  (no overlap / sources on tank shell / clear of solids / openings>=3 m / axis<=8 m)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "chemical_plant_v11.world"))
