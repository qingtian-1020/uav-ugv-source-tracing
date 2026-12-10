#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_uav_x500.py -- 用上游 click_navigation 同款 PX4 x500 外观生成双无人机模型。

为什么是 x500
    上游仓库 https://github.com/hxsdds/click_navigation 里**没有无人机模型文件**：
    uav_dog_sim 只有 world + launch；无人机执行层是 PX4 Offboard（/fmu/in/*），
    机体就是 PX4 自带的 x500（本机 ~/PX4-Autopilot/Tools/simulation/gz/models/x500_base）。

为什么不能直接 include x500
    x500 原厂 SDF = x500_base（纯刚体 + 传感器）+ 4 个 MulticopterMotorModel。
    它没有速度接口插件，必须由 PX4 飞控往 command/motor_speed 发电機转速；
    本项目不用 PX4，用的是 gz 原生 MulticopterVelocityControl（收 /cmd_vel）。
    所以做法是：**外观照抄 x500，控制仍走速度环**。

产出
    models/x500_base/meshes/*            从 PX4 复制（GZ_SIM_RESOURCE_PATH=models 可解析）
    models/uav1/model.sdf                外观 x500 + 速度控制 + PX4 传感器组 + 8 线雷达
    models/uav2/model.sdf                同上，robotNamespace=uav2，话题 /uav2/*

不变的东西（回归安全）
    · 质量/惯量与 x500_base 完全一致（2.0 kg / 0.0217 / 0.04）
    · 碰撞盒保持 0.52 x 0.52 x 0.11（与上一版同尺寸，降落/净空判定不受影响）
    · MulticopterVelocityControl 的增益、rotorConfiguration 一字不改
    · 话题前缀仍是 /uav<N>/...（odom / cmd_vel / enable / imu / lidar）
"""
from __future__ import annotations

import argparse
import os
import shutil
import sys

# x500 的 4 个旋翼位置（与 x500_base/model.sdf 一致，顺序 rotor_0..3）
ROTORS = [
    # name, x, y, turning, prop_mesh
    ("rotor_0", 0.174, -0.174, "ccw", "1345_prop_ccw.stl"),
    ("rotor_1", -0.174, 0.174, "ccw", "1345_prop_ccw.stl"),
    ("rotor_2", 0.174, 0.174, "cw", "1345_prop_cw.stl"),
    ("rotor_3", -0.174, -0.174, "cw", "1345_prop_cw.stl"),
]

# 5010 电机座在 base_link 上的位置（x500_base 里是 4 个独立 visual）
MOTOR_BASES = [
    (0.174, 0.174),
    (-0.174, 0.174),
    (0.174, -0.174),
    (-0.174, -0.174),
]

SENSORS = """\
      <!-- ==================== PX4 机载传感器组（噪声照抄 x500_base） ==================== -->
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id>
        <topic>/{ns}/imu</topic>
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <visualize>false</visualize>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.0008726646</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.00637</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.00637</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.00686</stddev></noise></z>
          </linear_acceleration>
        </imu>
      </sensor>

      <sensor name="magnetometer_sensor" type="magnetometer">
        <gz_frame_id>base_link</gz_frame_id>
        <topic>/{ns}/mag</topic>
        <always_on>1</always_on>
        <update_rate>100</update_rate>
        <visualize>false</visualize>
        <magnetometer>
          <x><noise type="gaussian"><stddev>3e-7</stddev></noise></x>
          <y><noise type="gaussian"><stddev>3e-7</stddev></noise></y>
          <z><noise type="gaussian"><stddev>3e-7</stddev></noise></z>
        </magnetometer>
      </sensor>

      <sensor name="air_pressure_sensor" type="air_pressure">
        <gz_frame_id>base_link</gz_frame_id>
        <topic>/{ns}/baro</topic>
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <visualize>false</visualize>
        <air_pressure>
          <pressure>
            <noise type="gaussian">
              <mean>0</mean>
              <stddev>3</stddev>
            </noise>
          </pressure>
        </air_pressure>
      </sensor>

      <sensor name="navsat_sensor" type="navsat">
        <gz_frame_id>base_link</gz_frame_id>
        <topic>/{ns}/navsat</topic>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
        <visualize>false</visualize>
      </sensor>

      <!-- ==================== 8 线激光雷达（gpu_lidar，必须有渲染上下文） ==================== -->
      <sensor name="lidar_8line" type="gpu_lidar">
        <gz_frame_id>base_link</gz_frame_id>
        <topic>/{ns}/lidar</topic>
        <pose>0 0 0.055 0 0 0</pose>
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159265</min_angle>
              <max_angle>3.14159265</max_angle>
            </horizontal>
            <vertical>
              <samples>8</samples>
              <resolution>1</resolution>
              <min_angle>-0.26179939</min_angle>
              <max_angle>0.26179939</max_angle>
            </vertical>
          </scan>
          <range>
            <min>0.2</min>
            <max>100</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0</mean>
            <stddev>0.01</stddev>
          </noise>
        </lidar>
      </sensor>
"""


def motor_base_visuals() -> str:
    out = []
    for i, (x, y) in enumerate(MOTOR_BASES):
        out.append(f"""      <visual name="5010_motor_base_{i}">
        <pose>{x} {y} .032 0 0 -.45</pose>
        <geometry>
          <mesh>
            <scale>1 1 1</scale>
            <uri>model://x500_base/meshes/5010Base.dae</uri>
          </mesh>
        </geometry>
      </visual>
""")
    return "".join(out)


def rotor_link(name: str, x: float, y: float, prop: str) -> str:
    return f"""    <link name="{name}">
      <pose>{x} {y} 0.06 0 0 0</pose>
      <inertial>
        <mass>0.016076923076923075</mass>
        <inertia>
          <ixx>3.8464910483993325e-07</ixx>
          <iyy>2.6115851691700804e-05</iyy>
          <izz>2.649858234714004e-05</izz>
        </inertia>
      </inertial>
      <!-- x500 原厂桨叶与钟形座：pose/scale 逐字照抄 x500_base，只是搬到独立 rotor link 上，
           这样交给 MulticopterMotorModel 转起来（视觉降速 10x） -->
      <visual name="{name}_prop">
        <pose>-0.022 -0.14638461538461536 -0.016 0 0 0</pose>
        <geometry>
          <mesh>
            <scale>0.8461538461538461 0.8461538461538461 0.8461538461538461</scale>
            <uri>model://x500_base/meshes/{prop}</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.10 0.10 0.12 1</ambient>
          <diffuse>0.18 0.18 0.22 1</diffuse>
        </material>
      </visual>
      <visual name="{name}_bell">
        <pose>0 0 -.032 0 0 0</pose>
        <geometry>
          <mesh>
            <scale>1 1 1</scale>
            <uri>model://x500_base/meshes/5010Bell.dae</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.15 0.15 0.15 1</ambient>
          <diffuse>0.25 0.25 0.25 1</diffuse>
        </material>
      </visual>
    </link>
    <joint name="{name}_joint" type="revolute">
      <parent>base_link</parent>
      <child>{name}</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit>
          <lower>-1e+16</lower>
          <upper>1e+16</upper>
        </limit>
        <dynamics>
          <spring_reference>0</spring_reference>
          <spring_stiffness>0</spring_stiffness>
        </dynamics>
      </axis>
    </joint>
"""


def motor_plugin(ns: str, idx: int, name: str, turning: str) -> str:
    return f"""    <plugin filename="gz-sim-multicopter-motor-model-system"
            name="gz::sim::systems::MulticopterMotorModel">
      <robotNamespace>{ns}</robotNamespace>
      <jointName>{name}_joint</jointName>
      <linkName>{name}</linkName>
      <turningDirection>{turning}</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp>
      <timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity>
      <motorConstant>8.54858e-06</motorConstant>
      <momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <actuator_number>{idx}</actuator_number>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <motorSpeedPubTopic>motor_speed/{idx}</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>
"""


def build_sdf(ns: str) -> str:
    rotors = "".join(rotor_link(n, x, y, p) for n, x, y, _, p in ROTORS)
    plugs = "".join(motor_plugin(ns, i, n, t) for i, (n, _, _, t, _) in enumerate(ROTORS))
    return f"""<?xml version="1.0" ?>
<!--
  {ns} -- PX4 x500 外观 + MulticopterVelocityControl 速度环 + PX4 传感器组 + 8 线雷达

  由 scripts/make_uav_x500.py 生成，不要手改。
  外观来源：~/PX4-Autopilot/Tools/simulation/gz/models/x500_base（与上游
  click_navigation 用的机体同款）。控制来源：gz 原生速度控制插件（本项目不用 PX4）。
-->
<sdf version="1.9">
  <model name="{ns}">
    <pose>0 0 0.30 0 0 0</pose>
    <self_collide>false</self_collide>
    <static>false</static>
    <enable_wind>true</enable_wind>

    <link name="base_link">
      <inertial>
        <!-- x500 的质量/惯量：与速度控制增益匹配，保证起飞即稳 -->
        <mass>2.0</mass>
        <inertia>
          <ixx>0.02166666666666667</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.02166666666666667</iyy>
          <iyz>0</iyz>
          <izz>0.04</izz>
        </inertia>
      </inertial>

      <!-- x500 机身（四臂一体，碳纤维板 + FMUK66 贴图） -->
      <visual name="base_link_visual">
        <pose>0 0 .025 0 0 3.141592654</pose>
        <geometry>
          <mesh>
            <scale>1 1 1</scale>
            <uri>model://x500_base/meshes/NXP-HGD-CF.dae</uri>
          </mesh>
        </geometry>
      </visual>

{motor_base_visuals()}
      <collision name="body_collision">
        <pose>0 0 0.015 0 0 0</pose>
        <geometry>
          <box>
            <size>0.52 0.52 0.11</size>
          </box>
        </geometry>
        <surface>
          <contact>
            <ode>
              <min_depth>0.001</min_depth>
              <max_vel>0</max_vel>
            </ode>
          </contact>
          <friction>
            <ode />
          </friction>
        </surface>
      </collision>

{SENSORS.format(ns=ns)}    </link>

{rotors}
{plugs}
    <!-- ==================== 速度/姿态控制（本项目执行层，非 PX4） ==================== -->
    <plugin filename="gz-sim-multicopter-control-system"
            name="gz::sim::systems::MulticopterVelocityControl">
      <robotNamespace>{ns}</robotNamespace>
      <commandSubTopic>cmd_vel</commandSubTopic>
      <enableSubTopic>enable</enableSubTopic>
      <comLinkName>base_link</comLinkName>
      <velocityGain>6 6 10</velocityGain>
      <attitudeGain>4 4 2</attitudeGain>
      <angularRateGain>0.7 0.7 0.7</angularRateGain>
      <maximumLinearAcceleration>2 2 3</maximumLinearAcceleration>
      <maximumLinearVelocity>5 5 3</maximumLinearVelocity>
      <maximumAngularVelocity>3 3 3</maximumAngularVelocity>
      <rotorConfiguration>
        <rotor>
          <jointName>rotor_0_joint</jointName>
          <forceConstant>8.54858e-06</forceConstant>
          <momentConstant>0.016</momentConstant>
          <direction>1</direction>
        </rotor>
        <rotor>
          <jointName>rotor_1_joint</jointName>
          <forceConstant>8.54858e-06</forceConstant>
          <momentConstant>0.016</momentConstant>
          <direction>1</direction>
        </rotor>
        <rotor>
          <jointName>rotor_2_joint</jointName>
          <forceConstant>8.54858e-06</forceConstant>
          <momentConstant>0.016</momentConstant>
          <direction>-1</direction>
        </rotor>
        <rotor>
          <jointName>rotor_3_joint</jointName>
          <forceConstant>8.54858e-06</forceConstant>
          <momentConstant>0.016</momentConstant>
          <direction>-1</direction>
        </rotor>
      </rotorConfiguration>
    </plugin>

    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_topic>/{ns}/odom</odom_topic>
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <publish_tf>true</publish_tf>
    </plugin>

    <plugin filename="gz-sim-pose-publisher-system"
            name="gz::sim::systems::PosePublisher">
      <publish_link_pose>true</publish_link_pose>
      <publish_sensor_pose>true</publish_sensor_pose>
      <publish_collision_pose>false</publish_collision_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
    </plugin>
  </model>
</sdf>
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=os.path.expanduser("~/uav_dog_plume"),
                    help="项目根目录")
    ap.add_argument("--px4", default=os.path.expanduser("~/PX4-Autopilot"),
                    help="PX4-Autopilot 根目录（x500 模型来源）")
    args = ap.parse_args()

    src = os.path.join(args.px4, "Tools/simulation/gz/models/x500_base")
    if not os.path.isdir(src):
        print(f"[FAIL] 找不到 x500_base: {src}", file=sys.stderr)
        return 2

    dst = os.path.join(args.base, "models", "x500_base")
    os.makedirs(os.path.join(dst, "meshes"), exist_ok=True)
    os.makedirs(os.path.join(dst, "materials"), exist_ok=True)

    # 1. 复制 mesh 与贴图（GZ_SIM_RESOURCE_PATH=models 后 model://x500_base/... 可解析）
    copied = []
    for sub in ("meshes", "materials"):
        s = os.path.join(src, sub)
        d = os.path.join(dst, sub)
        if os.path.isdir(s):
            for name in os.listdir(s):
                sp, dp = os.path.join(s, name), os.path.join(d, name)
                if os.path.isdir(sp):
                    shutil.copytree(sp, dp, dirs_exist_ok=True)
                else:
                    shutil.copy2(sp, dp)
                copied.append(f"{sub}/{name}")

    # model.config（gz 找 model:// 时更规范）
    with open(os.path.join(dst, "model.config"), "w") as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>x500_base</name>\n'
                '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
                '  <author><name>PX4 Development Team</name></author>\n'
                '  <description>PX4 x500 airframe meshes (外观资源，动力学不在此文件)</description>\n'
                '</model>\n')

    print(f"[1/3] 复制 x500 资源 -> {dst}")
    print(f"      {len(copied)} 项: {', '.join(copied)}")

    # 2. 生成 uav1 / uav2
    for ns in ("uav1", "uav2"):
        out = os.path.join(args.base, "models", ns)
        os.makedirs(out, exist_ok=True)
        sdf = os.path.join(out, "model.sdf")
        # 关键：目标可能是软链（上一版是 uav1 -> 复制品），open("w") 会穿透软链改写源文件。
        # 先删掉再写，保证写的是本目录的真实文件。
        if os.path.islink(sdf) or os.path.exists(sdf):
            os.remove(sdf)
        with open(sdf, "w") as f:
            f.write(build_sdf(ns))
        with open(os.path.join(out, "model.config"), "w") as f:
            f.write(f'<?xml version="1.0"?>\n<model>\n  <name>{ns}</name>\n'
                    f'  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
                    f'  <description>PX4 x500 (外观) + MulticopterVelocityControl, ns={ns}</description>\n'
                    f'</model>\n')
        print(f"[2/3] 生成 {sdf}  ({os.path.getsize(sdf)} 字节)")

    # 3. 自检：外观必须是 x500、控制必须是速度环、话题必须是本命名空间
    bad = []
    for ns in ("uav1", "uav2"):
        t = open(os.path.join(args.base, "models", ns, "model.sdf")).read()
        checks = [
            ("x500 机身", "model://x500_base/meshes/NXP-HGD-CF.dae" in t),
            ("x500 桨叶", "1345_prop_ccw.stl" in t and "1345_prop_cw.stl" in t),
            ("x500 电机座", "5010Base.dae" in t),
            ("速度控制", "MulticopterVelocityControl" in t),
            ("命名空间", f"<robotNamespace>{ns}</robotNamespace>" in t),
            ("odom 话题", f"/{ns}/odom" in t),
            ("雷达", "lidar_8line" in t),
            ("无 sjtu 残留", "sjtu_quad_px4" not in t),
        ]
        for label, ok in checks:
            if not ok:
                bad.append(f"{ns}: {label}")
    if bad:
        print("[FAIL] 自检不通过: " + "; ".join(bad), file=sys.stderr)
        return 3
    print("[3/3] 自检通过：x500 外观 / 速度控制 / 命名空间 / 无 sjtu 残留")
    return 0


if __name__ == "__main__":
    sys.exit(main())
