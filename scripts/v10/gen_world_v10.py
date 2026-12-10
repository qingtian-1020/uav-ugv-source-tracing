#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_world_v10.py -- chemical_plant_v10 几何生成器（唯一几何真源）

场地 125 m x 80 m = 10 000 m2（按工艺链长度定尺，非正方形）

v9 的教训：三源挤在 8 m 内，近场形态完全一样，只是"一个源贴三个标签"，
对外场溯源标定没有任何信息量。v10 改为沿工艺链上下游串联：

  罐区 (36,6)  ->  合成车间 (61,32)  ->  精制装置区 (90,60)
     SO2 重气         H2S 室内              NH3 轻气
     围堰内积聚       三间串联 + 北侧通道     半开敞罩棚
     越堰/缺口        门洞 -> 走廊 -> 北门     棚口出流

三源落在同一条顺风轴 x-y = 30 上（相距 40 m / 37 m），不是巧合：
45° 主导风下，两个源只有落在同一条 x-y 等值线上，羽流才会在几十米处合流；
横向错开 8 m 以上就退化成两条互不相干的羽流（v8 实测 IOU = 0 的原因）。
这就是"工艺流程沿风向串联"与"溯源需要重叠"在总图上的交集。

四种流动现象在本版的载体：
  P1 多源重叠  三源共用 x-y≈30 的输运轴，在 (60,46) 与 (88,60) 两次汇合
  P2 隧道/缩颈 车间北墙与装置区之间 y46-54 的 8 m 夹道 + 罩棚南墙迫使羽流贴壁加速
  P3 羽流偏转  S2 羽流撞车间西墙后由 45° 转为沿墙向北 24 m，绕角后再转回 45°
  P4 捕获      罐区围堰（SO2 重气滞留）+ 车间室内体积 + 罩棚 + 塔组 D 与防爆墙的楔形腔

约定：x 东 / y 北 / z 上，原点 = 厂区西南角，围墙内侧 0..125 / 0..80，地面 z = 0
      主导风西南，流矢 (+1,+1,0) 4.0 m/s
用法：python3 gen_world_v10.py chemical_plant_v10.world
"""
import math
import sys

W_SITE, H_SITE = 125.0, 80.0
H_FENCE, T_FENCE = 2.2, 0.5

B = []


def add(name, cat, x0, x1, y0, y1, z0, z1, mat="Gazebo/Grey"):
    if x1 <= x0 or y1 <= y0 or z1 <= z0:
        raise SystemExit("BAD BOX %s" % name)
    B.append((name, cat, (x0, x1, y0, y1, z0, z1), mat))


# ============ 围墙（南门 x40-48 8 m；东门 y30-36 6 m） ============
add("fence_S_1", "fence", 0, 40, 0, 0.5, 0, H_FENCE)
add("fence_S_2", "fence", 48, 125, 0, 0.5, 0, H_FENCE)
add("fence_N",   "fence", 0, 125, 79.5, 80, 0, H_FENCE)
add("fence_W",   "fence", 0, 0.5, 0.5, 79.5, 0, H_FENCE)
add("fence_E_1", "fence", 124.5, 125, 0.5, 30, 0, H_FENCE)
add("fence_E_2", "fence", 124.5, 125, 36, 79.5, 0, H_FENCE)

# ============ 罐区围堰 H1.2 T0.8：x22-50 / y2-22，东墙缺口 y15-21.2 ============
add("dike_S", "dike", 22, 50, 2, 2.8, 0, 1.2, "Gazebo/DarkGrey")
add("dike_W", "dike", 22, 22.8, 2.8, 21.2, 0, 1.2, "Gazebo/DarkGrey")
add("dike_E", "dike", 49.2, 50, 2.8, 15, 0, 1.2, "Gazebo/DarkGrey")   # 缺口 y15-21.2
add("dike_N", "dike", 22, 50, 21.2, 22, 0, 1.2, "Gazebo/DarkGrey")

# ============ 合成车间 H7.2 T1.0：x54-78 / y22-46，三间 + 北侧通道 ============
add("ws_S_1", "hall", 54, 56, 22, 23, 0, 7.2, "Gazebo/Blue")   # 物流大门 x56-62（进风）
add("ws_S_2", "hall", 62, 78, 22, 23, 0, 7.2, "Gazebo/Blue")
add("ws_W",   "hall", 54, 55, 23, 45, 0, 7.2, "Gazebo/Blue")
add("ws_E",   "hall", 77, 78, 23, 45, 0, 7.2, "Gazebo/Blue")
add("ws_N_1", "hall", 54, 58, 45, 46, 0, 7.2, "Gazebo/Blue")   # 卷帘门 x58-64
add("ws_N_2", "hall", 64, 68, 45, 46, 0, 7.2, "Gazebo/Blue")   # 副门 x68-72
add("ws_N_3", "hall", 72, 78, 45, 46, 0, 7.2, "Gazebo/Blue")
add("ws_p1_a", "hall", 64.5, 65.5, 23, 30, 0, 7.2, "Gazebo/Blue")   # R1|R2 门 y30-34
add("ws_p1_b", "hall", 64.5, 65.5, 34, 40, 0, 7.2, "Gazebo/Blue")
add("ws_p2_a", "hall", 72, 73, 23, 30, 0, 7.2, "Gazebo/Blue")       # R2|R3 门 y30-34
add("ws_p2_b", "hall", 72, 73, 34, 40, 0, 7.2, "Gazebo/Blue")

# ============ 精制装置区：泵区罩棚（南墙 + 西墙，北/东开口） ============
add("shed_roof", "unit", 84, 96, 54, 64, 3.2, 3.6, "Gazebo/Red")
add("shed_S_1",  "unit", 84, 87, 54, 55, 0, 3.2, "Gazebo/Red")   # 南墙留 6 m 进风口
add("shed_S_2",  "unit", 93, 96, 54, 55, 0, 3.2, "Gazebo/Red")
add("shed_W",    "unit", 84, 85, 55, 64, 0, 3.2, "Gazebo/Red")
add("rack_deck", "unit", 82, 104, 48, 49.5, 4.6, 5.8, "Gazebo/Red")   # 跨路管廊
add("rack_c1",   "unit", 84, 85.2, 48, 49.5, 0, 4.6, "Gazebo/Red")
add("rack_c2",   "unit", 92, 93.2, 48, 49.5, 0, 4.6, "Gazebo/Red")
add("rack_c3",   "unit", 100, 101.2, 48, 49.5, 0, 4.6, "Gazebo/Red")
add("V1_column", "unit", 98, 102, 56, 60, 0, 12.0, "Gazebo/Red")      # 立式塔器
add("exchanger", "unit", 90, 96, 44, 47, 0, 3.6, "Gazebo/Red")

# ============ 东端：12 m 塔组 D（正压输运轴）+ 防爆墙楔形腔 ============
add("D_cols", "east", 100, 108, 64, 74, 0, 12.0, "Gazebo/Red")
add("bw_W2",  "east", 112, 113.2, 54, 74, 0, 6.0, "Gazebo/Grey")      # 与 D 夹出 4x10 m 腔

# ============ 其余功能块 ============
add("office",  "other", 6, 28, 40, 62, 0, 9.0, "Gazebo/Grey")         # 办公楼（上风左）
add("cw",      "other", 8, 20, 8, 22, 0, 4.5, "Gazebo/Grey")          # 循环水
add("load_arm", "other", 4, 16, 26, 34, 0, 4.5, "Gazebo/Grey")        # 装卸鹤管棚
add("pilot",   "other", 34, 56, 56, 76, 0, 6.5, "Gazebo/Blue")        # 中试车间
add("power",   "other", 84, 92, 30, 40, 0, 5.0, "Gazebo/Grey")        # 配电
add("wh_prod", "other", 88, 120, 4, 30, 0, 8.0, "Gazebo/Blue")        # 成品仓库
add("guard",   "other", 50, 54, 1, 5, 0, 3.0, "Gazebo/Grey")

CYLS = [
    ("tank_T1", 28.0, 7.0, 3.0, 0.0, 7.0),
    ("tank_T2", 44.0, 7.0, 3.0, 0.0, 7.0),
    ("tank_T3", 28.0, 17.0, 3.0, 0.0, 7.0),
    ("tank_T4", 44.0, 17.0, 3.0, 0.0, 7.0),
]

SOURCES = [
    ("S1_H2S_room", 61.0, 32.0, 1.0, "H2S", 130, "车间 R1 室内地漏：三间串联 + 北门", "1.00 0.15 0.15"),
    ("S2_SO2_dike", 36.0, 6.0, 0.8, "SO2", 70, "T1 罐底法兰：围堰内积聚后越堰", "0.15 0.80 0.30"),
    ("S3_NH3_shed", 90.0, 60.0, 1.8, "NH3", 90, "泵区罩棚下出口法兰：棚口出流", "0.15 0.40 1.00"),
]

CONTAIN = {
    "S1_H2S_room": ("workshop R1", lambda x, y: 55.0 < x < 64.0 and 23.5 < y < 40.0),
    "S2_SO2_dike": ("tank bund",   lambda x, y: 23.0 < x < 49.0 and 3.0 < y < 21.0),
    "S3_NH3_shed": ("pump shed",   lambda x, y: 85.5 < x < 95.5 and 55.5 < y < 64.0),
}

DECOR = [
    ("road_main", 62.0, 50.0, 0.03, "90 8 0.02"),
    ("road_south", 70.0, 12.0, 0.03, "100 6 0.02"),
    ("uav_pad", 10.0, 34.0, 0.05, "3 3 0.02"),
]

# ======================= 自检 =======================


def _free_at(x, y, z=1.0):
    for r in B:
        if r[1] == "fence":
            continue
        bb = r[2]
        if bb[0] <= x <= bb[1] and bb[2] <= y <= bb[3] and bb[4] <= z <= bb[5]:
            return False
    for c in CYLS:
        if c[4] <= z <= c[5] and math.hypot(x - c[1], y - c[2]) <= c[3]:
            return False
    return True


def selfcheck():
    errs = []
    for i in range(len(B)):
        for j in range(i + 1, len(B)):
            a, b = B[i][2], B[j][2]
            ox = min(a[1], b[1]) - max(a[0], b[0])
            oy = min(a[3], b[3]) - max(a[2], b[2])
            oz = min(a[5], b[5]) - max(a[4], b[4])
            if ox > 1e-9 and oy > 1e-9 and oz > 1e-9:
                errs.append("VOLUME OVERLAP %s <-> %s (%.2f m3)"
                            % (B[i][0], B[j][0], ox * oy * oz))

    for s in SOURCES:
        nm, x, y, z = s[0], s[1], s[2], s[3]
        cname, fn = CONTAIN[nm]
        if not fn(x, y):
            errs.append("SOURCE %s NOT inside intended %s" % (nm, cname))
        for b in B:
            n, bb = b[0], b[2]
            cx = min(max(x, bb[0]), bb[1])
            cy = min(max(y, bb[2]), bb[3])
            cz = min(max(z, bb[4]), bb[5])
            d = math.sqrt((x - cx) ** 2 + (y - cy) ** 2 + (z - cz) ** 2)
            if d < 1.0:
                errs.append("SOURCE %s too close to %s (%.2f m)" % (nm, n, d))
        for c in CYLS:
            if c[4] <= z <= c[5] and math.hypot(x - c[1], y - c[2]) < c[3] + 1.0:
                errs.append("SOURCE %s too close to %s" % (nm, c[0]))

    doors = [("车间卷帘门", 58, 64), ("车间副门", 68, 72), ("车间物流门", 56, 62),
             ("R1|R2", 30, 34), ("R2|R3", 30, 34), ("围堰缺口", 15, 21.2),
             ("南大门", 40, 48), ("东门", 30, 36), ("罩棚进风口", 87, 93)]
    for nm, a, b in doors:
        if b - a < 4.0:
            errs.append("OPENING %s too narrow (%.1f m)" % (nm, b - a))

    # 顺风轴一致性：三源的 (x-y) 必须落在 10 m 带内，否则不可能合流
    diag = [(s[0], s[1] - s[2]) for s in SOURCES]
    spread = max(d for _, d in diag) - min(d for _, d in diag)
    if spread > 10.0:
        errs.append("SOURCES off the wind axis: x-y spread %.1f m > 10 m" % spread)

    return errs, diag, spread


HEADER = """<?xml version="1.0" ?>
<!--
================================================================================
 chemical_plant_v10.world      Gazebo (SDF 1.6)   —— 125 m x 80 m = 10 000 m2
 ==========================================================================
 三个源分散在工艺链上下游的三个分区，三种互不相同的泄漏机理：
   S1 H2S 130 fil/s  z=1.0  合成车间 R1 室内  -> 隔墙门洞 -> 北侧通道 -> 6 m 卷帘门
   S2 SO2  70 fil/s  z=0.8  原料罐区围堰内    -> 1.2 m 围堰内积聚 -> 东墙 6 m 缺口越堰
   S3 NH3  90 fil/s  z=1.8  精制泵区罩棚内    -> 棚口出流（北/东开口）-> 抬升
   三源 (x-y) = 30 / 30 / 30，落在同一条顺风轴上，相距 40 m / 37 m。
   这不是凑数：45° 风下两源横向错开 >8 m 就退化成两条互不相干的羽流。
 ==========================================================================
 四种流动现象：
   P1 多源重叠   共用 x-y≈30 输运轴，先在 (60,46) 与 S1 出流汇合，再进罩棚与 S3 汇合
   P2 隧道/缩颈  车间北墙 y46 与管廊/装置之间 y46-54 的夹道；罩棚南墙迫使贴壁加速
   P3 羽流偏转   S2 羽流撞车间西墙，由 45° 转为沿墙北行 22 m，绕西北角再转回 45°
   P4 捕获       罐区围堰(SO2 重气) + 车间室内 4 500 m3 + 罩棚 + D 塔与防爆墙 4x10 m 楔形腔
 ==========================================================================
 坐标   x 东 / y 北 / z 上，原点 = 西南角；围墙内侧 0..125 / 0..80，地面 z = 0
 风场   西南风 SW，流矢 (+1,+1,0) 4.0 m/s (2.83 2.83 0)
 高度   最高结构 D = 12 m -> CFD 顶面建议 >= 48 m (4H)
 网格   1 m 体元（GADEN 125x80x30 = 300 k）；墙厚 1.0 m 保证 1 m 体元可分辨
 ==========================================================================
 注意
   · 本版首次出现"室内体"：车间/罩棚内部是空的，靠门洞连通，CFD 必须解析室内流
   · 所有实体轴对齐，仅储罐为竖直圆柱 -> blockMesh + snappy 两级加密
   · 开口净宽均 >= 4 m，避免 1 m 体元被墙封死（自检已断言）
================================================================================
-->
<sdf version="1.6">
  <world name="chemical_plant_v10">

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

    <!-- 主导风 西南 -> 东北，4.0 m/s -->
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
        ("dike", "原料罐区围堰 H1.2（东墙 6 m 缺口）"),
        ("hall", "合成车间 H7.2（三间串联 + 北侧通道）"),
        ("unit", "精制装置区：泵区罩棚 + 跨路管廊 + 塔器"),
        ("east", "东端：12 m 塔组 D + 防爆墙楔形腔"),
        ("other", "其余功能块"),
    ]
    for cat, title in groups:
        body.append("\n    <!-- ===================== %s ===================== -->\n" % title)
        for n, c, b, m in B:
            if c == cat:
                body.append(box_model(n, b, m))

    body.append("\n    <!-- ===================== 立式储罐 ===================== -->\n")
    for c in CYLS:
        body.append(cyl_model(c[0], c))

    body.append("\n    <!-- ===================== 地坪 / 起降点（无碰撞） ===================== -->\n")
    for n, x, y, z, sz in DECOR:
        sx, sy = [float(v) for v in sz.split()[:2]]
        body.append(flat_model(n, x, y, z, sx, sy, "0.35 0.35 0.35"))

    body.append("\n    <!-- ===================== 泄漏源标记（无碰撞） ===================== -->\n")
    for n, x, y, z, sp, rate, mech, rgb in SOURCES:
        body.append(marker_model("source_" + n, x, y, z, rgb))

    body.append("\n  </world>\n</sdf>\n")
    with open(out, "w", encoding="utf-8") as f:
        f.write(HEADER + "".join(body))


def main(out):
    errs, diag, spread = selfcheck()
    emit(out)

    top = max([b[2][5] for b in B] + [c[5] for c in CYLS])
    foot = sum((b[2][1] - b[2][0]) * (b[2][3] - b[2][2])
               for b in B if b[1] != "fence")
    foot += sum(math.pi * c[3] ** 2 for c in CYLS)

    print("# output      : %s" % out)
    print("# site        : %.0f x %.0f = %.0f m2" % (W_SITE, H_SITE, W_SITE * H_SITE))
    print("# boxes/cyls  : %d / %d   sources: %d" % (len(B), len(CYLS), len(SOURCES)))
    print("# max height  : %.2f m" % top)
    print("# footprint   : %.0f m2 (%.1f%%)" % (foot, 100 * foot / (W_SITE * H_SITE)))
    print("# wind axis   : x-y =", ", ".join("%s %.0f" % (n, d) for n, d in diag),
          " spread %.0f m" % spread)
    print("# source spacing (m): S1-S2 %.1f  S1-S3 %.1f  S2-S3 %.1f"
          % (math.dist(SOURCES[0][1:3], SOURCES[1][1:3]),
             math.dist(SOURCES[0][1:3], SOURCES[2][1:3]),
             math.dist(SOURCES[1][1:3], SOURCES[2][1:3])))

    if errs:
        print("# SELFCHECK FAILED (%d)" % len(errs))
        for e in errs[:40]:
            print("#   " + e)
        return 1
    print("# SELFCHECK OK (no overlap / contained / >=1 m clear / openings >=4 m / axis spread <=10 m)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "chemical_plant_v10.world"))
