#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_rviz_urdf.py -- 生成 RViz 用的两个 URDF（不是给 gz 用的）。

WHY 单独做 URDF
    gz 里的机体是单刚体 SDF（狗把 12 段腿烘焙成静态视觉，飞机用 SDF 描述）；
    RViz 的 RobotModel 只吃 URDF，而且要能显示 12 个关节的腿、4 个旋翼。
    所以这里从上游原始文件转出两份"纯可视化"URDF，与 gz 的模型互不影响。

输入
    上游 go2_description/urdf/robot.urdf      （19 link / 12 revolute joint）
    models/x500_base/meshes/*                 （x500 外观）

输出
    ros2_ws/src/click_nav_v8/urdf/go2_rviz.urdf
    ros2_ws/src/click_nav_v8/urdf/x500_rviz.urdf

关键处理
    1. 上游 URDF 的 mesh 写成 file:///home/tlab-uav/... （别人的机器），这里统一
       改写成 package://click_nav_v8/meshes/... 的逻辑路径；真实目录由
       click_nav_sim.launch.py 在运行时注入，仓库里不存任何绝对路径。
    2. 删掉 <ros2_control> / <transmission>：RViz 不认，而且引用了本项目没有的硬件插件。
    3. 狗的关节角度不烘焙，交给 joint_state 发布器（visual_bridge.py），
       这样以后想让腿动起来改一个数就行。
"""
from __future__ import annotations

import argparse
import os
import sys
import xml.etree.ElementTree as ET

STANCE = {"hip": 0.0, "thigh": 0.8, "calf": -1.5}   # 与 scripts/make_go2_model.py 一致

# 输出到 URDF 的 mesh 前缀：必须是**逻辑路径**，不能是本机绝对路径。
# 旧版这里写的是 file:///home/<用户>/uav_dog_plume/models/...，谁 clone 到别的
# 目录 / 换台机器，RViz 里三个机体全部空白且不报错。
#
# 狗直接用 go2_description 包：它本来就必须存在（b2 的 ros2_control 后端从
# 这个包的 xacro 生成 URDF），且它的 meshes/ 与原来 models/go2_unitree/meshes/
# 逐字节相同（trunk.dae sha256 e52bebbb...）。于是全仓的 Go2 网格从 3 份收到 2 份：
#   go2_description/meshes  -> ROS 侧（RViz）
#   models/go2_legged/meshes-> gz 侧（model:// 由 GZ_SIM_RESOURCE_PATH 解析）
GO2_MESH_URI = "package://go2_description/meshes"
# x500 没有对应的 ROS 包，走"逻辑前缀 + launch 运行时注入"（见 _inject_mesh_root）
X500_MESH_URI = "package://click_nav_v8/meshes/x500_base/meshes"


def convert_go2(src_urdf: str, mesh_dir: str, out_urdf: str) -> int:
    tree = ET.parse(src_urdf)
    root = tree.getroot()

    # 1. 删掉 RViz 不认 / 依赖缺失的块
    removed = []
    for tag in ("ros2_control", "transmission", "gazebo"):
        for el in list(root.findall(tag)):
            root.remove(el)
            removed.append(tag)

    # 2. mesh 路径重写（file:///home/tlab-uav/.../meshes/xxx.dae -> package:// 逻辑路径）
    n_mesh, missing = 0, set()
    for mesh in root.iter("mesh"):
        old = mesh.get("filename", "")
        base = os.path.basename(old)
        mesh.set("filename", GO2_MESH_URI + "/" + base)
        n_mesh += 1
        # 缺网格只警告不中断：这里校验的是本机磁盘，与写进 URDF 的 URI 无关
        if not os.path.isfile(os.path.join(mesh_dir, base)):
            missing.add(base)

    # 3. 给关节加上 limit 合法性检查（上游 thigh 限位写的是 [-1.57, 3.49]，站姿 0.8 在范围内）
    for joint in root.findall("joint"):
        lim = joint.find("limit")
        if joint.get("type") == "revolute" and lim is not None:
            lo = float(lim.get("lower", "0"))
            hi = float(lim.get("upper", "0"))
            name = joint.get("name", "")
            key = "hip" if "hip" in name else ("thigh" if "thigh" in name else "calf")
            q = STANCE[key]
            if not lo <= q <= hi:
                print(f"  [WARN] {name} 站姿 {q} 超出限位 [{lo}, {hi}]", file=sys.stderr)

    ET.indent(tree, space="  ")
    tree.write(out_urdf, encoding="utf-8", xml_declaration=True)
    print(f"[go2 ] {out_urdf}")
    print(f"       link={len(root.findall('link'))} joint={len(root.findall('joint'))} "
          f"mesh={n_mesh} 删除块={len(removed)}")
    if missing:
        print(f"  [FAIL] 缺网格: {sorted(missing)}", file=sys.stderr)
        return 1
    return 0


X500_TMPL = """<?xml version="1.0" encoding="utf-8"?>
<!--
  x500_rviz.urdf — PX4 x500 的纯可视化 URDF（由 scripts/make_rviz_urdf.py 生成）

  用途：RViz 的 RobotModel display。gz 里跑的是 SDF，这份 URDF 不参与仿真。
  几何/位姿逐字照抄 ~/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf，
  这样 RViz 看到的和 Gazebo 里是同一架飞机。
-->
<robot name="x500">
  <material name="carbon"><color rgba="0.18 0.18 0.20 1"/></material>
  <material name="prop"><color rgba="0.10 0.10 0.12 1"/></material>

  <link name="base_link">
    <visual name="body">
      <origin xyz="0 0 0.025" rpy="0 0 3.141592654"/>
      <geometry><mesh filename="{mesh}/NXP-HGD-CF.dae"/></geometry>
    </visual>
    <visual name="motor_base_0">
      <origin xyz="0.174 0.174 0.032" rpy="0 0 -0.45"/>
      <geometry><mesh filename="{mesh}/5010Base.dae"/></geometry>
      <material name="carbon"/>
    </visual>
    <visual name="motor_base_1">
      <origin xyz="-0.174 0.174 0.032" rpy="0 0 -0.45"/>
      <geometry><mesh filename="{mesh}/5010Base.dae"/></geometry>
      <material name="carbon"/>
    </visual>
    <visual name="motor_base_2">
      <origin xyz="0.174 -0.174 0.032" rpy="0 0 -0.45"/>
      <geometry><mesh filename="{mesh}/5010Base.dae"/></geometry>
      <material name="carbon"/>
    </visual>
    <visual name="motor_base_3">
      <origin xyz="-0.174 -0.174 0.032" rpy="0 0 -0.45"/>
      <geometry><mesh filename="{mesh}/5010Base.dae"/></geometry>
      <material name="carbon"/>
    </visual>
  </link>
{rotors}
</robot>
"""

ROTOR_TMPL = """
  <link name="{name}">
    <visual name="{name}_prop">
      <origin xyz="-0.022 -0.14638462 -0.016" rpy="0 0 0"/>
      <geometry>
        <mesh filename="{mesh}/{prop}" scale="0.84615385 0.84615385 0.84615385"/>
      </geometry>
      <material name="prop"/>
    </visual>
    <visual name="{name}_bell">
      <origin xyz="0 0 -0.032" rpy="0 0 0"/>
      <geometry><mesh filename="{mesh}/5010Bell.dae"/></geometry>
      <material name="carbon"/>
    </visual>
  </link>
  <joint name="{name}_joint" type="continuous">
    <parent link="base_link"/>
    <child link="{name}"/>
    <origin xyz="{x} {y} 0.06" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
"""

ROTORS = [
    ("rotor_0", 0.174, -0.174, "1345_prop_ccw.stl"),
    ("rotor_1", -0.174, 0.174, "1345_prop_ccw.stl"),
    ("rotor_2", 0.174, 0.174, "1345_prop_cw.stl"),
    ("rotor_3", -0.174, -0.174, "1345_prop_cw.stl"),
]


def make_x500(mesh_dir: str, out_urdf: str) -> int:
    missing = [f for _, _, _, f in ROTORS if not os.path.isfile(os.path.join(mesh_dir, f))]
    for extra in ("NXP-HGD-CF.dae", "5010Base.dae", "5010Bell.dae"):
        if not os.path.isfile(os.path.join(mesh_dir, extra)):
            missing.append(extra)
    if missing:
        print(f"[FAIL] x500 缺网格: {sorted(set(missing))}", file=sys.stderr)
        return 1
    rotors = "".join(ROTOR_TMPL.format(name=n, x=x, y=y, prop=p, mesh=X500_MESH_URI)
                     for n, x, y, p in ROTORS)
    with open(out_urdf, "w") as f:
        f.write(X500_TMPL.format(mesh=X500_MESH_URI, rotors=rotors))
    print(f"[x500] {out_urdf}  link=5 joint=4")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=os.path.expanduser("~/uav_dog_plume"))
    ap.add_argument("--upstream",
                    default=os.path.expanduser("~/work/click_navigation"))
    ap.add_argument("--out", default="", help="输出目录，默认 <base>/ros2_ws/src/click_nav_v8/urdf")
    args = ap.parse_args()

    out_dir = args.out or os.path.join(args.base, "ros2_ws/src/click_nav_v8/urdf")
    os.makedirs(out_dir, exist_ok=True)

    # 狗的网格源：go2_description 包（与 GO2_MESH_URI 指向同一处，这里只用于
    # 生成时校验"文件确实在"，避免产出一份指向空文件的 URDF）
    go2_mesh = os.path.join(args.base, "ros2_ws/src/go2_description/meshes")
    x500_mesh = os.path.join(args.base, "models/x500_base/meshes")

    src = os.path.join(args.upstream,
                       "src/quadruped_ros2_control/descriptions/unitree/"
                       "go2_description/urdf/robot.urdf")
    if not os.path.isfile(src):
        print(f"[FAIL] 找不到上游 URDF: {src}", file=sys.stderr)
        return 2

    rc = convert_go2(src, go2_mesh, os.path.join(out_dir, "go2_rviz.urdf"))
    rc |= make_x500(x500_mesh, os.path.join(out_dir, "x500_rviz.urdf"))
    return rc


if __name__ == "__main__":
    sys.exit(main())
