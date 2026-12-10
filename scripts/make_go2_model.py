#!/usr/bin/env python3
"""按上游 Go2 的 URDF 真实装配关系生成 Gazebo 模型。

为什么不直接 `gz sdf -p robot.urdf`：
  转换出来的 SDF 有 12 个自由关节，没有步态控制器，腿会立刻瘫成一团。
本项目不需要步态（VelocityControl 直接推整机），所以把站姿角度
(thigh=0.8, calf=-1.5) 用正向运动学烘焙进每个视觉的静态位姿，
整机仍是单刚体，物理与原来完全一致，外观换成真实 Go2 网格。

用法：
  python3 make_go2_model.py            # 生成并打印自检
"""
from __future__ import annotations

import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

SRC = "/home/cdb/work/click_navigation/src/quadruped_ros2_control/descriptions/unitree/go2_description"
DEST = "/home/cdb/uav_dog_plume/models/go2_unitree"
MODEL_NAME = "go2"
# model:// 后面跟的是**目录名**（GZ_SIM_RESOURCE_PATH 下的子目录），
# 写错只会报 "Unable to find file with URI"，实体照样生成但不可见。
URI_DIR = os.path.basename(DEST)
ENTITY = "b2"   # 与 launch 里 create -name 一致（话题名不依赖它，但 frame_id 要对）

# 站姿（rad）。calf 限位 [-2.72, -0.84]，thigh 限位 [-1.57, 3.49]
STANCE = {"hip": 0.0, "thigh": 0.8, "calf": -1.5}

LEGS = ("FL", "FR", "RL", "RR")


# ---------------------------------------------------------------- 旋转工具
def rpy2R(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def R2rpy(R):
    sp = -R[2][0]
    sp = max(-1.0, min(1.0, sp))
    pitch = math.asin(sp)
    if abs(sp) < 0.999999:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:  # 万向锁
        roll = math.atan2(-R[1][2], R[1][1])
        yaw = 0.0
    return roll, pitch, yaw


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def axis_rot(axis, q):
    ax, ay, az = axis
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    c, s = math.cos(q), math.sin(q)
    C = 1 - c
    return [
        [c + ax * ax * C, ax * ay * C - az * s, ax * az * C + ay * s],
        [ay * ax * C + az * s, c + ay * ay * C, ay * az * C - ax * s],
        [az * ax * C - ay * s, az * ay * C + ax * s, c + az * az * C],
    ]


def fl(v):
    return " ".join(f"{x:.6f}" for x in v)


# ---------------------------------------------------------------- 解析 URDF
def parse_urdf(path):
    root = ET.parse(path).getroot()
    links = {}
    for link in root.findall("link"):
        vis = []
        for v in link.findall("visual"):
            o = v.find("origin")
            g = v.find("geometry")
            mesh = g.find("mesh") if g is not None else None
            if mesh is None:
                continue
            vis.append({
                "xyz": [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()],
                "rpy": [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()],
                "file": os.path.basename(mesh.get("filename")),
                "scale": mesh.get("scale", "1 1 1"),
            })
        col = None
        c = link.find("collision")
        if c is not None:
            o = c.find("origin")
            g = c.find("geometry")
            box = g.find("box") if g is not None else None
            if box is not None:
                col = {
                    "xyz": [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()],
                    "rpy": [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()],
                    "size": [float(x) for x in box.get("size").split()],
                }
        links[link.get("name")] = {"visuals": vis, "collision": col}

    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        ax = j.find("axis")
        joints[j.get("name")] = {
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "xyz": [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()],
            "rpy": [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()],
            "axis": [float(x) for x in (ax.get("xyz", "0 0 1") if ax is not None else "0 0 1").split()],
        }
    return links, joints


def joint_value(name):
    low = name.lower()
    if "hip" in low:
        return STANCE["hip"]
    if "thigh" in low:
        return STANCE["thigh"]
    if "calf" in low:
        return STANCE["calf"]
    return 0.0


# ---------------------------------------------------------------- 正向运动学
def fk(links, joints, root_link="trunk"):
    pose = {root_link: ([0.0, 0.0, 0.0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]])}
    changed = True
    guard = 0
    while changed and guard < 200:
        changed = False
        guard += 1
        for jn, j in joints.items():
            if j["child"] in pose or j["parent"] not in pose:
                continue
            pt, pR = pose[j["parent"]]
            oR = rpy2R(*j["rpy"])
            t = [pt[i] + mv(pR, j["xyz"])[i] for i in range(3)]
            R = mm(pR, oR)
            if j["type"] in ("revolute", "continuous"):
                R = mm(R, axis_rot(j["axis"], joint_value(jn)))
            pose[j["child"]] = (t, R)
            changed = True
    return pose


# ---------------------------------------------------------------- 主流程
def main():
    urdf = os.path.join(SRC, "urdf", "robot.urdf")
    links, joints = parse_urdf(urdf)
    pose = fk(links, joints)

    # 收集所有视觉
    visuals = []
    for lname, (t, R) in pose.items():
        info = links.get(lname)
        if not info:
            continue
        for v in info["visuals"]:
            tv = [t[i] + mv(R, v["xyz"])[i] for i in range(3)]
            Rv = mm(R, rpy2R(*v["rpy"]))
            rpy = R2rpy(Rv)
            visuals.append({"link": lname, "file": v["file"], "scale": v["scale"],
                            "xyz": tv, "rpy": rpy})

    # 脚底高度 → 决定整机抬升量（脚球碰撞半径 0.02）
    feet = []
    for leg in LEGS:
        k = f"{leg}_foot"
        if k in pose:
            feet.append(pose[k][0][2])
    if not feet:
        print("找不到 *_foot 链，FK 失败")
        return 1
    foot_z = min(feet)
    lift = 0.02 - foot_z          # 脚球最低点落到 z=0
    print(f"脚心最低 z = {foot_z:.4f} m -> 整机抬升 {lift:.4f} m")

    for v in visuals:
        v["xyz"][2] += lift

    # 复制网格
    meshes_dst = os.path.join(DEST, "meshes")
    os.makedirs(meshes_dst, exist_ok=True)
    used = sorted({v["file"] for v in visuals})
    for f in used:
        s = os.path.join(SRC, "meshes", f)
        if not os.path.exists(s):
            print(f"缺网格 {f}")
            return 1
        shutil.copy2(s, os.path.join(meshes_dst, f))
    print(f"网格 {len(used)} 个：{', '.join(used)}")

    # 生成 SDF
    L = []
    L.append('<?xml version="1.0" ?>')
    L.append("<!--")
    L.append("  由 scripts/make_go2_model.py 自动生成，请勿手改。")
    L.append("  几何来源：upstream click_navigation / go2_description（Unitree Go2 原厂网格）。")
    L.append("  关节：站姿烘焙成静态位姿（thigh 0.8 / calf -1.5 rad），整机单刚体；")
    L.append("       没有步态控制器，运动由 gz-sim-velocity-control-system 直接推整机。")
    L.append(f"  base_link（= Go2 trunk）离地 {lift:.3f} m，脚球最低点落在 z=0。")
    L.append("-->")
    L.append('<sdf version="1.9">')
    L.append(f'  <model name="{MODEL_NAME}">')
    L.append("    <self_collide>false</self_collide>")
    L.append("    <static>false</static>")
    L.append('    <link name="base_link">')
    total_mass = 6.921 + 4 * (0.678 + 1.152 + 0.154 + 0.06)
    L.append("      <inertial>")
    L.append(f"        <mass>{total_mass:.3f}</mass>")
    L.append("        <inertia>")
    L.append("          <ixx>0.10</ixx><iyy>0.32</iyy><izz>0.36</izz>")
    L.append("          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>")
    L.append("        </inertia>")
    L.append("      </inertial>")

    # 碰撞：躯干一个盒子 + 四个脚球（够用；本机是运动学驱动，不做接触求解）
    L.append('      <collision name="trunk_collision">')
    L.append(f"        <pose>{fl([0.0, 0.0, lift - 0.02])} 0 0 0</pose>")
    L.append("        <geometry><box><size>0.3762 0.2000 0.1400</size></box></geometry>")
    L.append("      </collision>")
    for leg in LEGS:
        k = f"{leg}_foot"
        if k not in pose:
            continue
        t, _ = pose[k]
        L.append(f'      <collision name="{leg.lower()}_foot_collision">')
        L.append(f"        <pose>{fl([t[0], t[1], t[2] + lift])} 0 0 0</pose>")
        L.append("        <geometry><sphere><radius>0.02</radius></sphere></geometry>")
        L.append("      </collision>")

    # 视觉：真实网格
    for i, v in enumerate(visuals):
        L.append(f'      <visual name="vis_{v["link"].lower()}_{i}">')
        L.append(f'        <pose>{fl(v["xyz"])} {fl(v["rpy"])}</pose>')
        L.append("        <geometry>")
        L.append("          <mesh>")
        L.append(f"            <uri>model://{URI_DIR}/meshes/{v['file']}</uri>")
        L.append(f"            <scale>{v['scale']}</scale>")
        L.append("          </mesh>")
        L.append("        </geometry>")
        L.append("        <cast_shadows>true</cast_shadows>")
        L.append("      </visual>")

    # 传感器：与原 b2_simple 一致，话题不变
    L.append('      <sensor name="imu" type="imu">')
    L.append("        <always_on>true</always_on>")
    L.append("        <update_rate>100</update_rate>")
    L.append("        <topic>/b2/imu</topic>")
    L.append(f"        <gz_frame_id>{ENTITY}/base_link</gz_frame_id>")
    L.append("      </sensor>")
    L.append("    </link>")

    L.append("""
    <plugin filename="gz-sim-velocity-control-system"
            name="gz::sim::systems::VelocityControl">
      <topic>/b2/cmd_vel</topic>
      <initial_linear>0 0 0</initial_linear>
      <initial_angular>0 0 0</initial_angular>
    </plugin>

    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <dimensions>2</dimensions>
      <odom_publish_frequency>50</odom_publish_frequency>
      <odom_topic>/b2/odom</odom_topic>
    </plugin>

    <plugin filename="gz-sim-pose-publisher-system"
            name="gz::sim::systems::PosePublisher">
      <publish_link_pose>true</publish_link_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_nested_model_pose>true</publish_nested_model_pose>
      <use_pose_vector_msg>false</use_pose_vector_msg>
      <update_frequency>20</update_frequency>
    </plugin>""")
    L.append("  </model>")
    L.append("</sdf>")

    sdf_path = os.path.join(DEST, "model.sdf")
    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")

    cfg = f"""<?xml version="1.0"?>
<model>
  <name>Unitree Go2</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>uav_dog_plume</name>
    <email>none@example.com</email>
  </author>
  <description>
    真实 Unitree Go2 外观，网格取自上游 click_navigation 的 go2_description。
    关节站姿烘焙为静态位姿，整机单刚体，由 VelocityControl 推着走；话题与原
    b2_simple 占位体完全一致（/b2/cmd_vel, /b2/odom, /b2/imu）。
  </description>
</model>
"""
    with open(os.path.join(DEST, "model.config"), "w", encoding="utf-8") as f:
        f.write(cfg)

    # 自检
    print(f"SDF  -> {sdf_path}")
    print(f"视觉数 {len(visuals)}，涉及 link: {sorted({v['link'] for v in visuals})}")
    zs = [v["xyz"][2] for v in visuals]
    xs = [v["xyz"][0] for v in visuals]
    ys = [v["xyz"][1] for v in visuals]
    print(f"视觉包围盒 x[{min(xs):.3f},{max(xs):.3f}] y[{min(ys):.3f},{max(ys):.3f}] z[{min(zs):.3f},{max(zs):.3f}]")
    bad = [v for v in visuals if not os.path.exists(os.path.join(meshes_dst, v["file"]))]
    if bad:
        print("网格缺失：", [b["file"] for b in bad])
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
