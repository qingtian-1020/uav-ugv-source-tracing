#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_world_v9.py  --  chemical_plant_v9 几何生成器（唯一几何真源）

设计目标（四个流动现象，按优先级）：
  P1 多源羽流重叠  —— 三条带围出 8 m 宽、40 m 长的东西向峡谷 C1，三源置于其迎风喇叭口，
                      低层气体只能经峡谷一条通道外泄 => 重叠由几何强制
  P2 街道峡谷隧道效应 —— C1 中段 (x58-64) 加管廊凸台，净宽 8 -> 6 m，形成局部缩颈
  P3 羽流偏转      —— 峡谷出口正对 12 m 高精馏塔组 D，射流撞击后被劈成南北两瓣
  P4 捕获效应      —— D 背风面 6 m 深凹腔 (x84-90, y33-45)，两侧各 3 m 开口

约定：x 东 / y 北 / z 上，原点厂区西南角，围墙内侧 0..100，地面 z=0
      主导风西南 -> 流矢 (1,1,0) 4.0 m/s
用法：python3 gen_world_v9.py <out.world>
"""
import math
import sys

H_FENCE = 2.2
T_FENCE = 0.5

# name, kind, params
#   box: (x0, x1, y0, y1, z0, z1)
#   cyl: (cx, cy, r, z0, z1)
BOXES = [
    # ---------------- 围墙（南侧 6 m 大门 x40-46） ----------------
    ("fence_S_1",        (0.0, 40.0, 0.0, 0.5, 0.0, H_FENCE)),
    ("fence_S_2",        (46.0, 100.0, 0.0, 0.5, 0.0, H_FENCE)),
    ("fence_N",          (0.0, 100.0, 99.5, 100.0, 0.0, H_FENCE)),
    ("fence_W",          (0.0, 0.5, 0.5, 99.5, 0.0, H_FENCE)),
    ("fence_E",          (99.5, 100.0, 0.5, 99.5, 0.0, H_FENCE)),

    # ---------------- 罐区（西南角，低矮，狗作业区） ----------------
    ("dike_S_a",         (6.0, 14.0, 6.0, 6.3, 0.0, 1.2)),
    ("dike_S_b",         (17.0, 24.0, 6.0, 6.3, 0.0, 1.2)),
    ("dike_N",           (6.0, 24.0, 23.7, 24.0, 0.0, 1.2)),
    ("dike_W",           (6.0, 6.3, 6.3, 23.7, 0.0, 1.2)),
    ("dike_E",           (23.7, 24.0, 6.3, 23.7, 0.0, 1.2)),

    # ---------------- C1 南墙：仓库甲（含侧凹槽 P） ----------------
    ("L1a_warehouse_A",  (26.0, 44.0, 30.0, 40.0, 0.0, 7.0)),
    ("L1b_warehouse_B",  (52.0, 66.0, 30.0, 40.0, 0.0, 7.0)),
    ("L1_back_wall",     (44.0, 52.0, 30.0, 34.0, 0.0, 7.0)),   # 形成 x44-52,y34-40 的 8x6 侧凹腔
    ("rack_bump",        (58.0, 64.0, 40.0, 42.0, 0.0, 5.0)),   # 缩颈：C1 净宽 8 -> 6 m

    # ---------------- C1 北墙：装置框架 ----------------
    ("L2_process_frame", (26.0, 66.0, 48.0, 58.0, 0.0, 9.0)),

    # ---------------- C2：中试车间带 + 死端腔 ----------------
    ("L3_pilot_plant",   (26.0, 66.0, 66.0, 76.0, 0.0, 7.0)),
    ("C2_west_cap",      (24.0, 26.0, 58.0, 66.0, 0.0, 9.0)),   # C2 西端封口 -> 只留东口

    # ---------------- 偏转体 D + 背风凹腔 ----------------
    ("D_column_group",   (72.0, 84.0, 33.0, 45.0, 0.0, 12.0)),  # 全场最高，正对峡谷出口
    ("W1_baffle",        (90.0, 92.0, 30.0, 48.0, 0.0, 5.0)),   # 与 D 组成 6 m 深背风腔

    # ---------------- 下游附属 ----------------
    ("U1_utilities",     (84.0, 94.0, 60.0, 70.0, 0.0, 5.0)),
    ("loading_rack",     (70.0, 84.0, 84.0, 94.0, 0.0, 4.0)),
]

CYLS = [
    ("tank_T1", (10.5, 10.5, 2.5, 0.0, 3.0)),
    ("tank_T2", (19.5, 10.5, 2.5, 0.0, 3.0)),
    ("tank_T3", (10.5, 19.5, 2.5, 0.0, 3.0)),
    ("tank_T4", (19.5, 19.5, 2.5, 0.0, 3.0)),
]

# 泄漏源（不生成碰撞体，只生成标记）：name, x, y, z, species, color
SOURCES = [
    ("S1_H2S_ground", 18.0, 38.0, 0.8, "H2S", "1.0 0.15 0.15"),
    ("S2_NH3_high",   21.0, 42.0, 2.5, "NH3", "0.15 0.40 1.0"),
    ("S3_SO2_ground", 17.0, 46.0, 1.5, "SO2", "0.15 0.80 0.30"),
]

DECOR = [
    ("road_main_ew", 50.0, 44.0, 0.03, "90 4 0.02"),   # 长 90 m 沿 x 的峡谷地坪
    ("road_west_ns", 14.0, 62.0, 0.03, "4 90 0.02"),
    ("uav_pad", 12.0, 89.0, 0.05, "3 3 0.02"),
]

HEADER = """<?xml version="1.0" ?>
<!--
================================================================================
 chemical_plant_v9.world      Gazebo 9/11 (SDF 1.6)   —— 100 m x 100 m
 ==========================================================================
 目的：为"气体溯源"标定一个能同时产生四种流动现象的厂区
   P1 多源羽流重叠   峡谷 C1 (x26-66, y40-48, 净宽 8 m) 为唯一低层外泄通道
   P2 隧道/峡谷加速  C1 中段缩颈 (x58-64, 净宽降为 6 m)
   P3 羽流偏转       12 m 精馏塔组 D 正对峡谷出口，射流被劈为南北两瓣
   P4 捕获效应       D 背风 6 m 深凹腔 + 仓库侧凹槽 P (x44-52, y34-40)
 ==========================================================================
 坐标    x 东 / y 北 / z 上，原点 = 西南角；围墙内侧 0..100，地面 z = 0
 主导风  西南风 SW，流矢 (+1,+1,0) 4.0 m/s  (2.83 2.83 0)
 最高结构 D = 12 m  ->  CFD 顶部建议 >= 48 m (4H)
 ==========================================================================
 注意
   · 全部为实心体块（massing），无室内房间：本版只关心室外流场与扩散
   · 所有碰撞体轴对齐，仅储罐为竖直圆柱 -> blockMesh + snappy 两级加密即可
   · 门洞/开口靠"留缺口"表达，缺口宽度 >= 3 m 以保证 1 m GADEN 体元仍是 Free
================================================================================
-->
<sdf version="1.6">
  <world name="chemical_plant_v9">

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
        <pose>50 50 165 0 1.5708 0</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>
"""


def box_model(name, b, mat="Gazebo/Grey"):
    cx = (b[0] + b[1]) / 2.0
    cy = (b[2] + b[3]) / 2.0
    cz = (b[4] + b[5]) / 2.0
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
    cx, cy, r, z0, z1 = c[:5]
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


def selfcheck():
    """实心体块互不体积重叠；源点不落在任何障碍物内"""
    errs = []
    for i in range(len(BOXES)):
        for j in range(i + 1, len(BOXES)):
            a, b = BOXES[i][1], BOXES[j][1]
            ox = min(a[1], b[1]) - max(a[0], b[0])
            oy = min(a[3], b[3]) - max(a[2], b[2])
            oz = min(a[5], b[5]) - max(a[4], b[4])
            if ox > 1e-9 and oy > 1e-9 and oz > 1e-9:
                errs.append("VOLUME OVERLAP %s <-> %s (%.2f m3)" % (BOXES[i][0], BOXES[j][0], ox * oy * oz))
    for s in SOURCES:
        _, x, y, z, _, _ = s
        for n, b in BOXES:
            if b[0] <= x <= b[1] and b[2] <= y <= b[3] and b[4] <= z <= b[5]:
                errs.append("SOURCE %s inside %s" % (s[0], n))
        for c in CYLS:
            g = c[1]
            if g[3] <= z <= g[4] and math.hypot(x - g[0], y - g[1]) <= g[2]:
                errs.append("SOURCE %s inside %s" % (s[0], c[0]))
    return errs


def main(out):
    errs = selfcheck()
    body = []
    body.append("\n    <!-- ===================== 场地地坪 ===================== -->\n")
    body.append(box_model("ground", (-20.0, 120.0, -20.0, 120.0, -0.4, 0.0), "Gazebo/DarkGrey"))

    body.append("\n    <!-- ===================== 围墙 ===================== -->\n")
    for n, b in BOXES[:5]:
        body.append(box_model(n, b, "Gazebo/Grey"))

    body.append("\n    <!-- ===================== 罐区（西南角） ===================== -->\n")
    for n, b in BOXES[5:10]:
        body.append(box_model(n, b, "Gazebo/Grey"))
    for n, c in CYLS:
        body.append(cyl_model(n, c))

    body.append("\n    <!-- ===================== C1 南墙：仓库甲 + 侧凹槽 ===================== -->\n")
    for n, b in BOXES[10:14]:
        body.append(box_model(n, b, "Gazebo/Blue"))

    body.append("\n    <!-- ===================== C1 北墙：装置框架 ===================== -->\n")
    body.append(box_model(*BOXES[14], "Gazebo/Red"))

    body.append("\n    <!-- ===================== C2 死端腔 / 中试车间 ===================== -->\n")
    for n, b in BOXES[15:17]:
        body.append(box_model(n, b, "Gazebo/Blue"))

    body.append("\n    <!-- ===================== 偏转塔组 D + 背风挡墙 ===================== -->\n")
    for n, b in BOXES[17:19]:
        body.append(box_model(n, b, "Gazebo/Red"))

    body.append("\n    <!-- ===================== 下游附属 ===================== -->\n")
    for n, b in BOXES[19:]:
        body.append(box_model(n, b, "Gazebo/Grey"))

    body.append("\n    <!-- ===================== 地坪 / 起降点（无碰撞） ===================== -->\n")
    for n, x, y, z, sz in DECOR:
        sx, sy = [float(v) for v in sz.split()[:2]]
        body.append(flat_model(n, x, y, z, sx, sy, "0.35 0.35 0.35"))

    body.append("\n    <!-- ===================== 泄漏源标记（无碰撞） ===================== -->\n")
    for n, x, y, z, sp, rgb in SOURCES:
        body.append(marker_model("source_" + n, x, y, z, rgb))

    body.append("\n  </world>\n</sdf>\n")
    txt = HEADER + "".join(body)
    with open(out, "w", encoding="utf-8") as f:
        f.write(txt)

    print("# generated %s" % out)
    print("# boxes=%d cyls=%d sources=%d" % (len(BOXES), len(CYLS), len(SOURCES)))
    top = max([b[5] for _, b in BOXES] + [c[1][4] for c in CYLS])
    print("# max height = %.2f m ; C1 clear width = 8.00 m ; neck = 6.00 m" % top)
    if errs:
        print("# SELFCHECK FAILED")
        for e in errs:
            print("#   " + e)
        return 1
    print("# SELFCHECK OK (no volume overlap, all sources in free space)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "chemical_plant_v9.world"))
