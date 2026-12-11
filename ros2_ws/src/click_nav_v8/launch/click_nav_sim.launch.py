#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""click_nav_sim.launch.py -- 厂区 + Go2 机器狗 + 双 x500 无人机 + 三套点击导航。

    ros2 launch click_nav_v8 click_nav_sim.launch.py                     # v8 厂区（默认）
    ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4           # v4 厂区（= 仓库 hxsdds/click_navigation）
    ros2 launch click_nav_v8 click_nav_sim.launch.py headless:=true
    ros2 launch click_nav_v8 click_nav_sim.launch.py rviz:=false sensors:=false
    ros2 launch click_nav_v8 click_nav_sim.launch.py scene:=v4 headless:=true

前置条件：跑之前必须 source 三个工作空间
    source /opt/ros/jazzy/setup.bash
    source ~/uav_dog_plume/gaden_ws/install/setup.bash   # gaden_msgs / gaden_player
    source ~/uav_dog_plume/ros2_ws/install/setup.bash
没 source gaden_ws 时 **v4 和 v8 都会失败**（2026-12-09 起 v4 也有了自己的
GADEN 工程，不再是合成羽流）。要退回解析模型就显式传 gas_source:=synthetic。

两套场景的差别（这就是 scene 参数存在的全部理由）
    scene:=v8   worlds/chemical_plant_v8_gz.world   100 m x 100 m，原点在厂区西南角
                地图 config/static_navigation_map_v8.json  340x340x36 @0.3 m，origin (0,0,0)
                狗   URDF（go2_description/xacro，2D+3D 激光，ros2_control 后端）
                气体 GADEN/OpenFOAM 真实场（v8: 三源 H2S+NH3+SO2，88 帧）

    scene:=v4   worlds/chemical_plant_v4_gz.world   100 m x 80 m，原点在场地正中
                地图 config/static_navigation_map_v4.json  346x266x36 @0.3 m，origin (-52,-40,0)
                     ^ 逐字节取自 hxsdds/click_navigation 的 maps/chemical_plant_v4_static11_known_0p3.bin
                狗   URDF（go2_description/xacro，unitree_guide_controller Trot，2D+3D 激光）
                气体 GADEN/OpenFOAM 真实场（v4: NH3 单源，353 帧 @2 s，135° 东南风）

为什么 v4 的地图不自己重新栅格化
    仓库那份 known 栅格是它自己 scripts/build_world_navigation_grid.py 用
    ground_band_m=[0.15,0.9] 扫出来的（对应 OctoMap chemical_plant_v4_static11.bt，
    0.15 m 体素）。同一个 world 用我们自己的 build_static_map 扫会得到另一套
    free/occupied 边界（层高选 0.3 vs 0.15、地面带取哪一层都不同），
    于是"地图和仓库一样"这句话就不成立了。直接复用二进制才叫一样。

启动时间线（照 v8 世界 486 837 单元、91 个碰撞体的实测加载耗时排的）
     0 s  gz sim 起世界
    +8  s  生成 b2
    +9  s  生成 uav1（models/uav1，PX4 x500 原厂外观）
    +10 s  生成 uav2
    +11 s  ros_gz_bridge（odom/cmd_vel/enable + clock + v4 的激光/IMU/关节）
    +12 s  三个 robot_state_publisher（RViz 的 RobotModel 靠它，与仿真无关）
    +12.2 s gaden_player（v4/v8 都有；OpenFOAM 风场 + GADEN 拉格朗日烟丝）
    +14 s  三个 click_nav 节点
    +14.5 s visual_bridge（odom -> TF + joint_states + 静态地图 + 目标标记）
    +14.6 s world_buildings（三维厂房，RViz 里和 Gazebo 同一份几何）
    +15 s  网页入口 8765
    +15.5 s sensor_suite ×3（五段传感器数学模型）
    +16.5 s plume_viz（三维气体扩散云团）
    +18 s  rviz2（三台模型 + 厂房 + 羽流同屏）

气体链路（v4 与 v8 同一套，2026-12-09 起）
    以前：sensor_suite 内置高斯烟羽 + plume_viz 同公式向量化 —— 均匀 4 m/s 风，
          羽流直穿厂房，和 CFD 无关。v4 早期连 CFD 都没有，只有合成羽流。
    现在：sensor_suite 与 plume_viz 都调 gaden_player 的 /odor_value，
          取该场景 OpenFOAM 风场喂给 GADEN 拉格朗日烟丝模型的结果。
          v8：cfd/site_100m_v8 → gaden_projects/plant_100m_v8（三源，88 帧）
          v4：cfd/site_v4      → gaden_projects/plant_v4     （NH3 单源，353 帧 @2 s）
          风场均非均匀：厂房背风面实测 0.3 m/s（来风 4 m/s），羽流绕流并在建筑后堆积。
          v4 的 135° 东南风（wind_uv = -2.83, +2.83）与 v8 的西南风方向相反，
          所以同一份几何、两套风场下羽流走向完全不同 —— 这是 v4/v8 对照的意义。
    对照实验：config/gas_scenarios.json 里 v4 保留了 6 个 synthetic 场景
          （gauss_3src / gauss_1src_nh3 / gauss_none / gauss_v8coords 等），
          与 v4_gaden_1src 只差 engine 一项，用来量"解析模型 vs GADEN"的差距。

为什么每架飞机要单独 spawn 一份模型
    话题名由 SDF 里的 robotNamespace 决定，两份模型才能让 /uav1/* 与 /uav2/* 互不干扰。

为什么 headless 也要渲染
    x500 的 8 线激光雷达与 Go2 的 lidar2d/lidar3d 都是 gpu_lidar，本机只装了 GPU 版，
    没有渲染就没有点云；-s 无窗口时必须补 --headless-rendering。

RViz 为什么要额外的节点
    gz 只发 nav_msgs/Odometry，没有 map->base_link 的 TF。
    visual_bridge + robot_state_publisher 就是补这些，缺一样 RViz 里就只能
    看到一个东西或者什么都没有。
    scene:=v4 时关节角由 gz 的 JointStatePublisher 经 /b2/joint_states 桥接过来，
    visual_bridge 要加 --use-gz-joints 闭嘴，否则两边抢同一条话题，腿会抽。
"""
import os
import sys

import xacro

from ament_index_python.packages import get_package_share_directory
from click_nav_v8 import world_prep
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PLATFORMS = (
    # 名称, kind, URDF 文件, 传感器安装高度
    ("b2", "dog", "go2_rviz.urdf", "0.35"),
    ("uav1", "drone", "x500_rviz.urdf", "0.15"),
    ("uav2", "drone", "x500_rviz.urdf", "0.15"),
)

# 速度闭环增益（velocity_trim）。两平台的执行层都是开环标定，实测跟踪误差
# 的方向和量级完全不同，所以增益分开给：
#   狗  ：步态周期 0.38 s，测速必须跨整周期才不被摆动污染 —— 差分窗口 0.8 s
#         + 1.5 Hz 低通，带宽压到 0.2 Hz，只修稳态。倾角保护用 0.6 s 低通后的
#         角度（狗的横滚每个周期都会摆到 0.3~0.4，拿瞬时峰值判会一直触发，
#         等于把闭环关掉）。
#   机  ：MulticopterVelocityControl 自带速度环（velocityGain 6），外面只能更
#         软。窗口可以短（无步态），kp 0.35 / ki 0.55 只吃风；加压上限给到 0.8
#         是因为 4 m/s 西南风需要实打实的空速补偿，倾角保护放到 0.6 rad。
TRIM_GAINS = {
    # 加压方向必须严控：实测开环**每一档都跑快**（+7%~+13%），闭环的工作
    # 几乎全是减速。上限 10% 正好把指令顶在控制器的 trot_vx_max=1.12 以内，
    # 这样即使 1.0 档的步态本身已经不稳，闭环也不会像之前那样把它推到 1.29
    # 再翻（corr 冲到 +0.293 那一次就是这么倒的）。减速方向留 0.80 的宽度，
    # 因为减速永远是安全的。
    "dog": {"kp": 0.45, "ki": 0.50, "i_limit": 0.10, "i_limit_abs": 0.12,
            "ref_step": 0.15, "integ_freeze": 1.50,
            "vel_window": 0.80, "vel_lpf_hz": 1.5,
            "tilt_guard": 0.28, "tilt_lpf_s": 0.60, "corr_rate": 0.16,
            "correction_up_ratio": 0.10, "correction_up_margin": 0.0,
            "correction_down_ratio": 0.80},
    "drone": {"kp": 0.35, "ki": 0.55, "i_limit": 0.40, "i_limit_abs": 0.45,
              "ref_step": 0.15, "integ_freeze": 1.00,
              "vel_window": 0.25, "vel_lpf_hz": 5.0,
              "tilt_guard": 0.60, "tilt_lpf_s": 0.20, "corr_rate": 0.60,
              # 侧向只对无人机开：v8 的 4 m/s 西南风把 0.5 m/s 的指令吹出
              # 0.14 m/s 横漂（方向偏 15°），不补就不是"速度矢量一致"。
              "side_loop": True, "kp_side": 0.45, "ki_side": 0.60,
              "i_limit_side": 0.30, "corr_side_rate": 0.40,
              "correction_up_ratio": 0.80, "correction_down_ratio": 0.80},
}


def _make_trims(context):
    """为每个平台起一层速度闭环：/<p>/cmd_vel_raw + /<p>/odom -> /<p>/cmd_vel。

    节点**总是**存在，只用 enabled 参数决定是否补差（false = 纯透传）。
    不能靠 IfCondition 让节点不启动：那样 click_nav 发的 _raw 就没人转发，
    平台直接不动 —— 一次"关掉闭环做 A/B"会变成"关掉整个平台"。
    """
    enabled = str(context.launch_configurations.get("velocity_trim", "true")).lower() \
        in ("1", "true", "yes", "on")
    actions = []
    for name, kind, _urdf, _z in PLATFORMS:
        params = {"input_topic": f"/{name}/cmd_vel_raw",
                  "output_topic": f"/{name}/cmd_vel",
                  "odom_topic": f"/{name}/odom",
                  "enabled": enabled}
        params.update(TRIM_GAINS.get(kind, TRIM_GAINS["drone"]))
        actions.append(Node(package="click_nav_v8", executable="velocity_trim",
                            name=f"velocity_trim_{name}", parameters=[params],
                            output="screen"))
    return actions

# 场景表：只放「与这个 world 绑定」的东西 —— 路径、出生点、气源、地图。
#
# 后端（狗怎么生成、飞机怎么飞）**不在**这张表里。它曾经在这里（v8=gz_plugin、
# v4=ros2_control），后果是「换个 world 就得换一套机器人」，而这在物理上毫无必要：
# 狗与飞机的模型资产只通过 GZ_SIM_RESOURCE_PATH 找 mesh，spawn 只需要一个
# world 名和一组坐标，两者都与具体 world 解耦。现在后端是全局参数：
#   dog_backend 默认 ros2_control（URDF + gz_quadruped_hardware + 真机力矩上限）
#   uav_backend 默认 gz（models/uavN 的 MulticopterVelocityControl），可切 px4
# 于是同一个 world 可以任选后端，任意 world 也可以用同一套机器人。
SCENES = {
    "v8": {
        "world": "worlds/chemical_plant_v8_gz.world",
        "world_name": "chemical_plant",
        "platforms": "config/platforms.json",              # share 相对
        "map_meta": "config/static_navigation_map_v8.json",  # share 相对
        # 导航只吃静态图（mapctl 验收过的候选）；scan_mapper 是并存的旁路，
        # 用来演示"雷达真的扫出了东西"并自检传感器链路，永不进决策链。
        # 省 CPU 就 slam:=false。
        "slam": "true",
        "geometry": "worlds/v8_geometry.json",              # base 相对
        # 狗没有 dog_model 字段：默认后端从 URDF 生成（带 2D+3D 激光），
        # gz_plugin 回退一律用 models/go2_legged，不按场景切模型。
        "b2_at": "43,3,0.35",
        "uav1_at": "50,70",
        "uav2_at": "68,55",
        "gas": "true",
        "gas_source": "gaden",
        "plume_source": "gaden",
        # gz_plugin 回退用 models/go2_legged（无关节发布器），靠 visual_bridge 摆站姿；
        # 默认后端是 ros2_control，关节角来自 joint_state_broadcaster，这个值只作兜底
        "gz_joints": "false",
        # v8 的唯一真值场。scenario 里同时锁定了引擎(gaden)、源坐标、风场，
        # 指纹见 config/gas_scenarios.json；不要在别处再抄一份源坐标。
        "gas_scenario": "v8_gaden_3src",
        "sources": "",
        "plume_bounds": "2,98,2,98",
        # GADEN 工程：gaden_player 的 projectPath（= configuration 目录）
        # 与 scene yaml（只用来对齐 /odor_value 的通道顺序）。
        "gaden_project": "gaden_projects/plant_100m_v8/environment_configurations/config1",
        "gaden_scene": ("gaden_projects/plant_100m_v8/environment_configurations/"
                        "config1/scenes/scene1.yaml"),
        # RViz 云团层高与色标：v8 源高 0.9/4.5 m，羽流抬到十几米，
        # 层取 0.9/2.5/4.5/7.0 m；cmax=3000 是 H2S 源位量级。
        "plume_layers": "0.9,2.5,4.5,7.0",
        "plume_cmin": "0.2",
        "plume_cmax": "3000",
    },
    "v4": {
        "world": "worlds/chemical_plant_v4_gz.world",
        "world_name": "chemical_plant_v4",
        "platforms": "config/platforms_v4.json",
        "map_meta": "config/static_navigation_map_v4.json",
        "slam": "true",
        "geometry": "worlds/v4_geometry.json",
        # z=0.45：go2_legged 是 12 自由度真机模型，站立时 base 离地约 0.33 m。
        # ros2_control 后端下这个 z 会被 clamp 到 [0.33, 0.35]（见 _make_dog_rc）：
        # 从 0.45 落下来是多 12 cm 自由落体，实测有概率把狗掀成倒扣。
        "b2_at": "-4,-6,0.45",
        "uav1_at": "-8,-8",
        "uav2_at": "0,-4",
        # v4 现在也有自己的 OpenFOAM+GADEN 工程（site_v4 135° 东南风 → plant_v4），
        # 所以默认就和 v8 走同一条链路：gaden_player 播 88 帧、plume_viz 查
        # /odor_value、sensor_suite 读同一个场。解析高斯降级为对照场景
        # （v4_gauss_3src），要它显式传 gas_scenario:=v4_gauss_3src。
        "gas": "true",
        "gas_source": "gaden",
        "plume_source": "gaden",
        "gz_joints": "true",
        "gas_scenario": "v4_gaden_1src",
        "sources": "",
        # 云团体素范围：v4 场地 x[-50,50] y[-40,40]
        "plume_bounds": "-48,48,-38,38",
        "gaden_project": "gaden_projects/plant_v4/environment_configurations/config1",
        "gaden_scene": ("gaden_projects/plant_v4/environment_configurations/"
                        "config1/scenes/scene1.yaml"),
        # v4 的羽流贴着机器狗高度走（核心 0-3 m，1-2 m 峰值 1663 ppm），
        # 所以四层压到 0.5/1.5/2.5/3.5 m —— 正好是 GADEN 的 k=0..3 体素中心。
        "plume_layers": "0.5,1.5,2.5,3.5",
        "plume_cmin": "0.2",
        "plume_cmax": "2000",
    },
}


def _pick(scene, v4_value, v8_value):
    """按 scene 选默认值。

    用 PythonExpression 而不是 OpaqueFunction：DeclareLaunchArgument 的
    default_value 只能是 substitution，而 OpaqueFunction 在求 default 时还没跑。
    命令行显式给了值时，launch 的参数覆盖优先于这里的 default，所以不影响手改。
    """
    return PythonExpression(
        ["'", v4_value, "' if '", scene, "' == 'v4' else '", v8_value, "'"])


def _scene(cfg):
    s = str(cfg.get("scene", "v8")).strip()
    return s if s in SCENES else "v8"


_RESOLVED = {}


def _resolve_world(cfg):
    """把 world 参数解析成「可启动的 world + world 名 + 它的几何」。

    这是「v4 那套机器人适用于所有 .world」的入口。三件事都在这里：

      1. 插件补齐。`gz-sim-imu-system` / `-contact-system` / `-navsat-system` 这些
         必须写在 **world** 里，写在模型里无效。纯几何 world（v9/v10 这类，
         `<plugin>` 数为 0）不补齐的话：狗穿地、IMU 不出数、PX4 永远不解锁，
         而且现象是"模型生成了但不动"，很容易被误判成控制算法的问题。
         world_prep 把补齐后的副本写进 ~/.cache，原 world 一个字节都不改。

      2. world 名。`ros_gz_sim create -world <name>` 必须与 SDF 里的
         `<world name=>` 完全一致，否则 create 报 "world not found" 而后面的
         桥接、控制器全部空转。用户传任意 world 时没法预先知道，所以从 SDF 读。

      3. 几何。RViz 的三维厂房 / 占用图都读 `worlds/<x>_geometry.json`。
         自定义 world 没有这份文件时，用 scripts/v8/parse_world.py 现生成
         —— 它就是原本生成 v4/v8 那两份 json 的同一段代码，格式天然一致。

    这个函数被 gz / spawn / 狗 / buildings 各调一次，所以结果按参数缓存，
    顺便保证解析日志只打一遍（而不是启动日志里刷 5 遍）。
    """
    key = (str(cfg.get("world", "")), str(cfg.get("world_name", "")),
           str(cfg.get("geometry", "")))
    if key in _RESOLVED:
        return _RESOLVED[key]

    base = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))
    spec = SCENES[_scene(cfg)]

    scene_world = os.path.abspath(os.path.join(base, spec["world"]))
    world = os.path.abspath(str(cfg.get("world") or scene_world))
    custom = world != scene_world
    raw_world = world                       # prep 之前的路径，几何按它命名

    info = world_prep.inspect(world) if os.path.isfile(world) else {}
    try:
        world = world_prep.prepare(world)
    except Exception as exc:                  # 补不了也得让 gz 试一次
        print(f"[click_nav] world_prep 失败，按原文件启动: {exc}")

    # world 名：自定义 world 一律从 SDF 读；场景内仍尊重命令行显式给的值
    name = str(cfg.get("world_name", "") or "").strip()
    if custom or name in ("", "auto"):
        name = info.get("world_name") or spec["world_name"]

    # 几何：自定义 world 且用户没另指定时，自动生成。
    # 传 raw_world 而不是 prep 后的路径：prep 文件名带内容哈希，
    # 用它会每改一次 world 就多攒一份几何缓存。
    geom = str(cfg.get("geometry", "") or "").strip()
    default_geom = os.path.abspath(os.path.join(base, spec["geometry"]))
    if custom and (not geom or os.path.abspath(geom) == default_geom):
        geom = world_prep.ensure_geometry(raw_world) or ""
    elif geom and not os.path.isfile(geom):
        geom = world_prep.ensure_geometry(raw_world) or ""

    out = {"world": world, "world_name": name, "geometry": geom,
           "custom": custom, "step": info.get("step")}
    _RESOLVED[key] = out
    injected = len([p for p in world_prep.PLUGINS if p[0] in (info.get("missing") or [])])
    print(f"[click_nav] world={os.path.basename(world)} name={name} "
          f"custom={custom} 补插件={injected} geometry={os.path.basename(geom) or '无'}")
    if info.get("step") and info["step"] > world_prep.MAX_OK_STEP:
        print(f"[click_nav] [!] 该 world 的 max_step_size={info['step']} > "
              f"{world_prep.MAX_OK_STEP}，controller_manager 会拒绝启动；"
              f"把 gz 物理步长改到 0.004 以下，或把 controller_manager.update_rate 降到 1/步长")
    return out


def _gz_env(gui=False):
    """gz 进程的环境变量。

    GZ_SIM_SYSTEM_PLUGIN_PATH 必须**追加**，不能覆盖：这个变量只在这些目录里
    找 System 插件（不查 LD_LIBRARY_PATH），默认值由 ros_gz 的 ament hook 设成
    /opt/ros/jazzy/lib。覆盖成只含 go2_gait_gz 的路径后，gz 就找不到
    gz_ros2_control / gz_quadruped_hardware，控制器起不来，spawner 会一直卡在
    等 /controller_manager。
    """
    models = os.environ.get("UAV_DOG_MODELS",
                            os.path.join(os.environ.get(
                                "UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume")),
                                "models"))
    env = {"GZ_SIM_RESOURCE_PATH": models}
    dirs = []
    try:
        from ament_index_python.packages import get_package_prefix
        for pkg in ("go2_gait_gz", "gz_quadruped_hardware"):
            dirs.append(os.path.join(get_package_prefix(pkg), "lib"))
    except Exception:                       # 没装这些包时保持原样
        pass
    prev = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "/opt/ros/jazzy/lib")
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(dirs + [prev])
    if gui:
        # 显卡后端由 GZ_GL_MODE 决定，默认让 WSL 上的 NVIDIA 真正出力。
        #
        # 本机实测（2026-12-07，RTX 5060 Laptop + /dev/dxg + Mesa 25.2.8）：
        #   glxinfo -B（不设变量）  → llvmpipe (LLVM 20.1.2), Accelerated: no
        #   GALLIUM_DRIVER=d3d12    → D3D12 (NVIDIA GeForce RTX 5060 Laptop GPU),
        #                             Accelerated: yes, OpenGL 4.6
        # 即 WSL2 的 NVIDIA 3D 加速走的是 Mesa 的 **d3d12 gallium**
        # （/dev/dxg → Windows D3D12 → NVIDIA 驱动），不是原生 GLX。
        # 不显式设 GALLIUM_DRIVER，Mesa 静默落到 llvmpipe：画面能出，
        # 但 486k 单元 + gpu_lidar 的厂区会慢到不可用。
        #
        # GZ_GL_MODE：
        #   auto（默认）  有 /dev/dxg 就走 NVIDIA d3d12，没有才 llvmpipe
        #   nvidia/d3d12  强制 NVIDIA d3d12（没 GPU 会直接报错，便于复现）
        #   llvmpipe      强制软渲染（GPU 被占满 / 驱动异常时的保命档）
        #   none          什么都不设，交给 Mesa 自己挑（排障用）
        mode = os.environ.get("GZ_GL_MODE", "auto").strip().lower()
        if mode in ("auto", ""):
            mode = "nvidia" if os.path.exists("/dev/dxg") else "llvmpipe"
        if mode in ("nvidia", "d3d12"):
            env.update({"MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA",
                        "GALLIUM_DRIVER": "d3d12",
                        "LIBGL_ALWAYS_SOFTWARE": "0"})
        elif mode == "llvmpipe":
            env.update({"GALLIUM_DRIVER": "llvmpipe",
                        "LIBGL_ALWAYS_SOFTWARE": "1"})
        elif mode != "none":
            print(f"[click_nav_sim] 未知 GZ_GL_MODE={mode!r}，按 auto 处理",
                  file=sys.stderr)
            mode = "auto"
        print(f"[click_nav_sim] gz GL 后端 = {mode}", file=sys.stderr)
    return env


def _launch_gz(context):
    """起 gz 世界。

    world 路径必须在这里（运行期）解析，而不是在描述构建期绑定
    LaunchConfiguration：自定义 world 需要先过 world_prep 补插件，
    而 world_prep 要读文件、要按内容哈希决定缓存路径，构建期做不到。
    """
    cfg = context.launch_configurations
    w = _resolve_world(cfg)
    headless = str(cfg.get("headless", "false")).strip().lower() == "true"
    verbose = str(cfg.get("gz_verbose", "2"))
    if not os.path.isfile(w["world"]):
        raise RuntimeError(f"world 不存在: {w['world']}")
    if headless:
        cmd = ["gz", "sim", "-r", "-s", "-v", verbose,
               "--headless-rendering", w["world"]]
        env = _gz_env(gui=False)
    else:
        cmd = ["gz", "sim", "-r", "-v", verbose, w["world"]]
        env = _gz_env(gui=True)
    # gz 是所有节点的时钟源（/clock）和几何源。它一退出，剩下的节点会继续
    # 发"上一帧"的状态：RViz 有窗口、网页有 ready:true、odom 还在跳，
    # 但世界是死的 —— 这就是最容易被误判成"代码回归"的半死状态。
    # 所以 gz 退出直接让 launch 整体退出（fail fast），而不是留一堆孤儿。
    return [ExecuteProcess(
        cmd=cmd, output="screen", additional_env=env,
        # headless 时 gz 全靠 --headless-rendering 出 gpu_lidar，退出同样致命
        on_exit=Shutdown(reason="gz sim 退出（仿真是全链路时钟源，直接收摊）"))]


def _spawn(period, world_name, sdf, name, xyz):
    x, y, z = xyz
    return TimerAction(
        period=period,
        actions=[Node(
            package="ros_gz_sim", executable="create",
            arguments=["-world", world_name, "-file", sdf, "-name", name,
                       "-x", str(x), "-y", str(y), "-z", str(z)],
            output="screen")])


def _make_spawns(context):
    """出生点必须在运行期解析：LaunchConfiguration 在描述构建期只是占位符。"""
    cfg = context.launch_configurations
    spec = SCENES[_scene(cfg)]
    models = cfg["models_dir"]
    # world 名从实际 world 文件读，保证与 gz 里的 <world name> 一致
    world_name = _resolve_world(cfg)["world_name"]
    backend = cfg.get("uav_backend", "gz")
    spots = []
    # ros2_control 后端：狗从 URDF 生成（-topic robot_description），不走 SDF；
    # 具体见 _make_dog_rc()。这里只负责飞机。
    # 回退模型固定 go2_legged：它是唯一同时带 lidar2d / lidar3d 的 SDF。
    # models/go2_unitree/model.sdf 只有一个 IMU、零 lidar —— 早先 v8 的
    # dog_model 指向它，于是"v8 的狗没雷达"只在回退路径上成立，却常被当成
    # 通用事实。该字段已删除，回退不再按场景切模型。
    if cfg.get("dog_backend", "ros2_control") != "ros2_control":
        spots.append(
            (8.0, os.path.join(models, "go2_legged", "model.sdf"), "b2",
             _split(cfg.get("b2_at"), (43.0, 3.0, 0.0))),
        )
    # px4 后端：机体由 PX4 自己 spawn（x500_0/x500_1），这里再生成一份 uavN
    # 就会出现两个机体抢同一个名字/话题。所以 px4 模式下跳过。
    if backend != "px4":
        spots += [
            (9.0, os.path.join(models, "uav1", "model.sdf"), "uav1",
             _split(cfg.get("uav1_at"), (50.0, 70.0, 0.35))),
            (10.0, os.path.join(models, "uav2", "model.sdf"), "uav2",
             _split(cfg.get("uav2_at"), (68.0, 55.0, 0.35))),
        ]
    return [_spawn(period, world_name, sdf, name, xyz) for period, sdf, name, xyz in spots]


def _make_dog_rc(context, stage):
    """ros2_control 后端的狗：URDF -> ros_gz_sim create -topic -> 控制器 -> 指令适配。

    这就是 hxsdds/click_navigation 的 spawn 方案：
        xacro(go2_description/robot.xacro, GAZEBO=true)
          -> robot_state_publisher（发布 /robot_description，transient_local）
          -> ros_gz_sim create -topic robot_description -name b2
          -> gz 内的 gz_ros2_control 起 controller_manager
          -> 外部 spawner 依次激活 joint_state_broadcaster /
             imu_sensor_broadcaster / unitree_guide_controller

    分三段下发（stage 0/1/2），因为 create 必须晚于 robot_description 出现，
    spawner 必须晚于 controller_manager 起来。spawner 自带 60 s 等待。

    与改造前的差别只有三处，都在 go2_description 里：
        · 力矩上限回到真机值 23.7 / 23.7 / 35.55 N·m（旧 SDF 是 80/80/90）
        · 足端力来自真实 force_torque 传感器，不再按“体重除支撑腿数”编造
        · 位姿/关节角由 gz 插件直发 /b2/odom、/b2/joint_states
    """
    cfg = context.launch_configurations if context is not None else {}
    if stage == 0:
        desc = get_package_share_directory("go2_description")
        urdf = xacro.process_file(
            os.path.join(desc, "xacro", "robot.xacro"),
            mappings={"GAZEBO": "true", "EXTERNAL_SENSORS": "true",
                      "CAMERA_SENSORS": "false", "LIDAR3D_SENSORS": "true"},
        ).toxml()
        # 这个 RSP 一份两用：/robot_description 供 ros_gz_sim create 与
        # gz_ros2_control 读取（必须无 frame_prefix、无命名空间，否则 CM 解析不了
        # link/joint 名）；TF 侧用 b2/ 前缀，和 RViz 里的 b2/base 对上。
        # 因此 _make_visuals 里不再为 b2 重复起一个 RSP（见那里的跳过分支）。
        # 关节角话题要显式重映射：ros2_control 后端的 joint_state_broadcaster
        # 发的是全局 /joint_states（gz_ros2_control 里的 controller_manager 没有
        # 命名空间），而本节点在 namespace=b2 下默认订阅 /b2/joint_states ——
        # 那条话题上没有真实数据（gz 侧无发布者、bridge 是空壳、visual_bridge
        # 被 --use-gz-joints 关掉），RViz 里四条腿会一直是僵直姿态。
        return [Node(package="robot_state_publisher", executable="robot_state_publisher",
                     namespace="b2", name="robot_state_publisher", output="screen",
                     remappings=[("robot_description", "/robot_description"),
                                 ("joint_states", "/joint_states")],
                     parameters=[{"use_sim_time": True, "robot_description": urdf,
                                  "frame_prefix": "b2/"}])]

    if stage == 1:
        x, y, z = _split(cfg.get("b2_at"), (43.0, 3.0, 0.33))
        # -z 的取值有物理含义，不是随便写个"高点好"：
        #   · URDF 站立时 trunk 中心在 0.31 m。原来写 0.42 = 让狗从 11 cm 高处
        #     自由落体，实测落地弹跳有概率把它掀成倒扣（roll -3.13），而倒扣
        #     之后 FIXEDSTAND 四条腿朝上、永远站不起来，adapter 就在 stand/trot
        #     之间每 1.8 s 空转一次 —— 表现为"速度包线第一档就 FALLEN"。
        #   · 太低（0.33 以下）会让腿先嵌进地面，被接触求解器弹出来。
        # 所以 clamp 到 [0.33, 0.35]：只比站立高度高 2–4 cm，落地几乎无冲击。
        # v4 场景表里写的 0.45 也会被这条规则拉回 0.35（那里是仓库脚本的落点）。
        z = min(max(z, 0.33), 0.35)
        return [Node(package="ros_gz_sim", executable="create", name="spawn_b2",
                     output="screen",
                     arguments=["-topic", "robot_description", "-name", "b2",
                                "-allow_renaming", "false",
                                "-x", str(x), "-y", str(y), "-z", str(z)])]

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    name="spawner_" + name, output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "60.0"],
                    parameters=[{"use_sim_time": True}])

    # yaw_max 必须等于步态真实的满杆偏航角速度，不是"想让它多大就多大"。
    # 实测：指令 0.10 rad/s（rx=-0.111，即 yaw_max=0.90）只转出 0.065，
    # 反推满杆 ≈0.585。写大了等于给所有转向指令乘一个小于 1 的系数，
    # 狗的掉头会慢到看起来像"原地摆动"。与 dog_cmd_adapter 的默认值一致。
    adapter = Node(package="click_nav_v8", executable="dog_cmd_adapter",
                   name="dog_cmd_adapter", output="screen",
                   parameters=[{"use_sim_time": True,
                                "vx_max": 1.12, "vy_max": 0.25, "yaw_max": 0.585}])
    return [spawner("joint_state_broadcaster"),
            spawner("imu_sensor_broadcaster"),
            spawner("unitree_guide_controller"),
            adapter]


def _make_px4(context):
    """uav_backend:=px4 时，为每架无人机起一个 PX4 offboard 桥接。

    MAVLink 端口规则来自 PX4 的 px4-rc.mavlink：
        udp_offboard_port_local  = 14580 + px4_instance   （PX4 自己绑）
        udp_offboard_port_remote = 14540 + px4_instance   （PX4 往这里发）
        udp_gcs_port_local       = 18570 + px4_instance
    所以第 i 架用 **14540 + i**。不要用 14550：那是 GCS 远端口，所有实例
    都往 14550 发，一个桥接会同时看到两架（实测 uav1 的桥接收到 sysid=2）。
    """
    cfg = context.launch_configurations
    uavs = [s.strip() for s in cfg.get("px4_uavs", "uav1").split(",") if s.strip()]
    nodes = []
    for i, name in enumerate(uavs):
        url = cfg.get(f"px4_url_{name}") or f"udpin:0.0.0.0:{14540 + i}"
        nodes.append(Node(
            package="click_nav_v8", executable="px4_offboard_bridge",
            name=f"px4_bridge_{name}",
            parameters=[{"platform": name, "url": url,
                         "control_mode": "position",
                         "publish_odom": True,
                         "origin_x": 0.0, "origin_y": 0.0}],
            output="screen"))
    return nodes


def _inject_mesh_root(urdf):
    """把 URDF 里的 package://click_nav_v8/meshes/... 换成本机 file:// 绝对路径。

    WHY 不在 URDF 里直接写 file:///home/<某人>/...：换一台机器、或者把仓库
    clone 到别的目录，RViz 里机体就变成空白 —— 而且不报错，RobotModel 只是
    没有网格，看起来像"模型加载失败"却查不到原因。

    只对 x500 生效：狗的网格用 package://go2_description/meshes（真包，RViz
    自己就能解析），只有 x500_base 没有对应的 ROS 包，才需要在运行时注入。
    物理位置由 UAV_DOG_BASE/models 决定，与 gz 侧 model.sdf 用 model:// 同源。
    """
    base = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))
    out = urdf.replace("package://click_nav_v8/meshes/",
                       "file://" + os.path.join(base, "models") + "/")
    if "file:///home/" in out:
        print("[visuals][WARN] URDF 里仍有 /home/ 绝对路径，RViz 模型会缺网格",
              file=sys.stderr)
    return out


def _make_visuals(context):
    """三个 robot_state_publisher：把 URDF 挂到各自的命名空间。

    frame_prefix 必须是 "b2/" 这种带斜杠的形式：robot_state_publisher 直接把它
    拼在 link 名前面，写成 "b2" 会得到 "b2trunk"，RViz 里模型直接消失。

    use_sim_time 必须开：gz 的 odom 时间戳是 /clock 的仿真时间，
    而 robot_state_publisher 默认用系统时间，两者差 6 个数量级，
    tf2 缓存里永远拼不出 map -> base -> trunk 这条链，RViz 就只剩一个空面板。
    """
    share = get_package_share_directory("click_nav_v8")
    backend = context.launch_configurations.get("dog_backend", "ros2_control")
    nodes = []
    for name, _kind, urdf_name, _z in PLATFORMS:
        # ros2_control 后端下，b2 的 RSP 已经由 _make_dog_rc(stage=0) 起了
        # （它同时负责 /robot_description）。这里再起一个会让同一批 link
        # 有两个 TF 发布者，tf2 报 TF_REPEATED_DATA，RViz 里模型会抖。
        if name == "b2" and backend == "ros2_control":
            continue
        path = os.path.join(share, "urdf", urdf_name)
        if not os.path.isfile(path):
            continue
        with open(path) as fh:
            urdf = _inject_mesh_root(fh.read())
        nodes.append(Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            namespace=name, name="robot_state_publisher",
            parameters=[{"robot_description": urdf, "frame_prefix": name + "/",
                         "use_sim_time": True}],
            output="screen"))
    return nodes


def _make_sensors(context):
    cfg = context.launch_configurations
    spec = SCENES[_scene(cfg)]
    share = get_package_share_directory("click_nav_v8")
    nodes = []
    scn = cfg.get("gas_scenario", "") or spec.get("gas_scenario", "")
    for i, (name, kind, _urdf, z_off) in enumerate(PLATFORMS):
        extra = []
        if scn:
            extra += ["--gas-scenario", scn,
                      "--map-meta", os.path.join(share, spec["map_meta"])]
        elif spec["sources"]:
            extra += ["--sources", spec["sources"]]
        nodes.append(Node(
            package="click_nav_v8", executable="sensor_suite",
            name=f"sensor_suite_{name}",
            parameters=[{"use_sim_time": True}],
            arguments=["--platform", name, "--kind", kind,
                       "--root", share,
                       "--profile", cfg.get("sensor_profile", "ec"),
                       "--seed", str(10 + i),
                       "--z-offset", z_off,
                       "--gas-source", cfg.get("gas_source", spec["gas_source"]),
                       "--odor-service", cfg.get("odor_service", "/odor_value"),
                       "--wind-service", cfg.get("wind_service", "/wind_value"),
                       "--gaden-scene", cfg.get("gaden_scene", "")] + extra,
            output="screen"))
    return nodes


def _make_vis_bridge(context):
    """visual_bridge：平台表 + 地图元数据 + 是否闭嘴关节。

    `--use-gz-joints` 表示"腿的真实关节角由 gz 提供"，visual_bridge 不再自己
    发一套假站姿 —— 两边同时发同一批关节会让 RViz 里的腿抽搐。
    它的正确值是**由后端决定的**，不该让人手填：
        ros2_control  -> joint_state_broadcaster 一直在发 /b2/joint_states（true）
        gz_plugin     -> 取决于该 SDF 有没有关节发布器（场景表里的兜底值）
    gz_joints 参数留空即自动；显式给 true/false 仍然可以覆盖。
    """
    cfg = context.launch_configurations
    spec = SCENES[_scene(cfg)]
    share = get_package_share_directory("click_nav_v8")
    args = ["--platforms", "b2,uav1,uav2", "--root", share,
            "--config", os.path.join(share, spec["platforms"]),
            "--map-meta", os.path.join(share, spec["map_meta"])]
    backend = str(cfg.get("dog_backend", "ros2_control")).strip()
    gj = str(cfg.get("gz_joints", "") or "").strip().lower()
    if gj not in ("true", "false"):
        gj = "true" if backend == "ros2_control" else str(spec["gz_joints"])
    if gj == "true":
        args.append("--use-gz-joints")
    return [Node(package="click_nav_v8", executable="visual_bridge",
                 name="click_nav_visual_bridge",
                 parameters=[{"use_sim_time": True}],
                 arguments=args, output="screen")]


def _make_buildings(context):
    """RViz 里的三维厂房：Marker.CUBE/CYLINDER，和 Gazebo 同一份几何源。

    几何路径在运行期解析，因为自定义 world 需要现生成
    （见 _resolve_world）。生成不出来时**不返回节点**而不是抛异常 ——
    少一堆厂房标记不影响导航与溯源，但一个 FileNotFoundError 会把
    整个 launch 拆掉，连带三台机器人都起不来。
    """
    cfg = context.launch_configurations
    geom = _resolve_world(cfg)["geometry"]
    if not geom:
        print("[click_nav] 没有可用的几何 json，跳过 world_buildings")
        return []
    return [Node(package="click_nav_v8", executable="world_buildings",
                 name="world_buildings",
                 parameters=[{"use_sim_time": True}],
                 arguments=["--geometry", geom,
                            "--topic", "/click_nav/buildings"],
                 output="screen")]


def _make_plume(context):
    cfg = context.launch_configurations
    spec = SCENES[_scene(cfg)]
    base = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))
    # 注意：base 是「项目根」（找 worlds/），share 是「包 share」
    # （找 config/gas_scenarios.json 与 maps/*.bin）。gas_scenario 必须用 share，
    # 否则 resolve() 找不到 registry 会让整个 launch 抛异常、把所有节点拆掉。
    share = get_package_share_directory("click_nav_v8")
    x0, x1, y0, y1 = spec["plume_bounds"].split(",")
    args = ["--root", base, "--topic", "/plume/viz",
            "--share", share,
            "--source", cfg.get("plume_source", spec["plume_source"]),
            "--odor-service", cfg.get("odor_service", "/odor_value"),
            "--gaden-scene", cfg.get("gaden_scene", ""),
            # 层高与色标必须跟场景走：v8 的羽流抬到 7 m、cmax 3000；
            # v4 的羽流贴地 0-3.5 m、峰值 1663 ppm。写死一套会在换场景后
            # 出现「云团全在脚下 / 整片看到底」两种极端。
            "--layers", cfg.get("plume_layers", spec["plume_layers"]),
            "--cmin", cfg.get("plume_cmin", spec["plume_cmin"]),
            "--cmax", cfg.get("plume_cmax", spec["plume_cmax"]),
            "--x-min", x0, "--x-max", x1, "--y-min", y0, "--y-max", y1]
    scn = cfg.get("gas_scenario", "") or spec.get("gas_scenario", "")
    if scn:
        args += ["--gas-scenario", scn,
                 "--map-meta", os.path.join(share, spec["map_meta"])]
    elif spec["sources"]:
        args += ["--sources", spec["sources"]]
    return [Node(package="click_nav_v8", executable="plume_viz",
                 name="plume_viz", parameters=[{"use_sim_time": True}],
                 arguments=args, output="screen")]


def generate_launch_description():
    share = get_package_share_directory("click_nav_v8")
    base = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))
    models = os.path.join(base, "models")

    scene = LaunchConfiguration("scene")
    world = LaunchConfiguration("world")
    world_name = LaunchConfiguration("world_name")
    headless = LaunchConfiguration("headless")
    gz_verbose = LaunchConfiguration("gz_verbose")
    gas = LaunchConfiguration("gas")
    gaden_project = LaunchConfiguration("gaden_project")
    models_dir = LaunchConfiguration("models_dir")
    platforms_cfg = LaunchConfiguration("platforms_cfg")
    use_rviz = LaunchConfiguration("rviz")
    use_sensors = LaunchConfiguration("sensors")
    use_buildings = LaunchConfiguration("buildings")
    use_plume = LaunchConfiguration("plume")
    use_slam = LaunchConfiguration("slam")
    geometry = LaunchConfiguration("geometry")
    uav_backend = LaunchConfiguration("uav_backend")
    dog_backend = LaunchConfiguration("dog_backend")

    v8 = SCENES["v8"]
    v4 = SCENES["v4"]

    # gz 与「世界解析」必须放在同一处、运行期执行：自定义 world 要先过
    # world_prep 补系统插件，改完的副本路径是内容哈希算出来的，构建期
    # 拿不到。见 _launch_gz / _resolve_world。
    gz = OpaqueFunction(function=_launch_gz)

    spawns = OpaqueFunction(function=_make_spawns)

    # 三段式生成狗（只在 dog_backend:=ros2_control 时的 v4 场景生效）
    dog_rc_0 = TimerAction(period=6.0, actions=[OpaqueFunction(
        function=_make_dog_rc, args=[0])],
        condition=IfCondition(PythonExpression(["'", dog_backend, "' == 'ros2_control'"])))
    dog_rc_1 = TimerAction(period=9.0, actions=[OpaqueFunction(
        function=_make_dog_rc, args=[1])],
        condition=IfCondition(PythonExpression(["'", dog_backend, "' == 'ros2_control'"])))
    dog_rc_2 = TimerAction(period=13.0, actions=[OpaqueFunction(
        function=_make_dog_rc, args=[2])],
        condition=IfCondition(PythonExpression(["'", dog_backend, "' == 'ros2_control'"])))

    bridge = TimerAction(period=11.0, actions=[Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=["--ros-args", "-p", "config_file:=" + os.path.join(share, "config", "bridge.yaml")],
        output="screen")])

    visuals = TimerAction(period=12.0, actions=[OpaqueFunction(function=_make_visuals)])

    # 速度闭环层要早于 click_nav_node 起来（它先发零速，等 raw 上来再转发），
    # 但两者都在 14 s 这一档：click_nav 是 20 Hz 持续发，丢掉头几十毫秒无妨。
    trims = TimerAction(period=13.8, actions=[OpaqueFunction(function=_make_trims)])

    navs = TimerAction(period=14.0, actions=[        Node(package="click_nav_v8", executable="click_nav_node",
             name="click_nav_b2",
             arguments=["--platform", "b2", "--root", share,
                        "--config", platforms_cfg],
             output="screen"),
        Node(package="click_nav_v8", executable="click_nav_node",
             name="click_nav_uav1",
             arguments=["--platform", "uav1", "--root", share,
                        "--config", platforms_cfg],
             output="screen"),
        Node(package="click_nav_v8", executable="click_nav_node",
             name="click_nav_uav2",
             arguments=["--platform", "uav2", "--root", share,
                        "--config", platforms_cfg],
             output="screen"),
    ])

    vis_bridge = TimerAction(period=14.5,
                             actions=[OpaqueFunction(function=_make_vis_bridge)])

    # gateway 不是 ROS 节点（没有 rclpy），用 ExecuteProcess 起，
    # 避免在 ROS graph 里挂一个永远不会出现的节点名。
    gateway = TimerAction(period=15.0, actions=[ExecuteProcess(
        cmd=["ros2", "run", "click_nav_v8", "click_nav_gateway",
             "--root", share, "--port", "8765", "--config", platforms_cfg],
        output="screen")])

    sensors = TimerAction(period=15.5, actions=[OpaqueFunction(function=_make_sensors)],
                          condition=IfCondition(use_sensors))

    # 三维建筑：读 world 对应的 geometry json（和静态地图同一份几何源），
    # 逐个 prim 发 Marker.CUBE/CYLINDER。RViz 里就有了和 Gazebo 一样的厂房，
    # 不再是那张只有色块的平面占用图。放在 sensors 之后、rviz 之前起来，
    # 靠 transient_local 把 latched 的 MarkerArray 留给晚到的 RViz。
    buildings = TimerAction(period=14.6,
                            actions=[OpaqueFunction(function=_make_buildings)],
                            condition=IfCondition(use_buildings))

    plume = TimerAction(period=16.5, actions=[OpaqueFunction(function=_make_plume)],
                        condition=IfCondition(use_plume))

    # uav_backend:=px4 —— 用 PX4 飞控栈替代 gz 内置 MulticopterVelocityControl。
    # 机体由外部 `scripts/px4_sitl_v4.sh` 生成，这里只起 MAVLink 桥接。
    px4_backends = TimerAction(
        period=13.0,
        actions=[OpaqueFunction(function=_make_px4)],
        condition=IfCondition(PythonExpression(["'", uav_backend, "' == 'px4'"])))

    # 激光建图（scan_mapper 订阅 /b2/scan 出 2D 栅格、/b2/points 出 3D 体素）。
    # 雷达不依赖场景：_make_dog_rc 生成 URDF 时固定 EXTERNAL_SENSORS=true、
    # LIDAR3D_SENSORS=true，所以 v8/v4/任意 world 的狗都带
    #   /b2/scan   2D  720 线 / 30 m / 10 Hz
    #   /b2/points 3D  720x16 / 40 m / 10 Hz
    # （早先这里写「只有 v4 有激光、v8 没有传感器」，那是 gz_plugin 回退后端的
    #  旧事实：models/go2_unitree/model.sdf 里只有一个 IMU。dog_model 字段已删，
    #  回退路径现在也固定 go2_legged，两套场景的雷达装配完全一致。）
    # 两个场景都默认开（并存定位）：导航唯一输入仍是静态图，scan_mapper 只
    # 证明"雷达扫得出东西"。--meta 必须跟着场景走 —— 以前写死 v4 的
    # 346x266@origin(-52,-40)，v8 世界里只有 20.6% 的厂区落在窗口内，波束被
    # 静默丢弃，产物却照样落盘，评审一看坐标系就穿帮。
    slam = TimerAction(period=17.0, actions=[Node(
        package="click_nav_v8", executable="scan_mapper",
        name="click_nav_scan_mapper",
        parameters=[{"use_sim_time": True}],
        arguments=["--platform", "b2", "--root", share,
                   "--meta", _pick(scene, os.path.join(share, v4["map_meta"]),
                                   os.path.join(share, v8["map_meta"])),
                   "--points-topic", "/b2/points",
                   "--max-range", "30",
                   "--save-every", "30"],
        output="screen")], condition=IfCondition(use_slam))

    # GADEN 播放器必须在 sensor_suite 之前就绪：sensor_suite 走 /odor_value
    # 拿真值。它读的是预计算浓度（sim.yaml 里 preCalculateConcentrations: true），
    # 实测启动后约 5 s 服务可用；12.2 s 起来，17 s 左右三台就有真值了。
    # use_sim_time：它每帧发的 /Gas_Distribution Marker 必须带仿真时间戳，
    # 否则 RViz（use_sim_time=true）收到的戳会比时钟早几个小时，Marker 看着
    # "在但不动"。播放节奏不受影响 —— gaden_player 的 countdown 用的是
    # steady_clock，与 ROS 时间无关。
    gaden = TimerAction(period=12.2, actions=[
        Node(package="gaden_player", executable="player", name="gaden_player",
             parameters=[{"projectPath": gaden_project, "playbackID": "scene1",
                          "player_freq": 0.5, "use_sim_time": True}],
             output="screen"),
    ], condition=IfCondition(gas))

    # WSL2 只给计算不给 OpenGL：不强制 Mesa 的 d3d12 后端，rviz2 会静默落到
    # llvmpipe（CPU 光栅化），表现为窗口几乎不刷新。
    rviz = TimerAction(period=18.0, actions=[Node(
        package="rviz2", executable="rviz2", name="rviz2",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", os.path.join(share, "rviz", "click_nav_v8.rviz")],
        output="screen",
        additional_env={"MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA",
                        "GALLIUM_DRIVER": "d3d12",
                        "LIBGL_ALWAYS_SOFTWARE": "0"})],
        condition=IfCondition(use_rviz))

    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="v4",
                              description="默认 v4（100x80 m，自己的 OpenFOAM+GADEN 单源 NH3 场）；"
                                          "启动时用 scene:=v8 切到 100x100 m 老厂区（GADEN 三源 H2S/NH3/SO2）"),
        DeclareLaunchArgument("world", default_value=_pick(
            scene, os.path.join(base, v4["world"]), os.path.join(base, v8["world"])),
                              description="任意 .world 路径。换成别的 world 时，插件由 "
                                          "click_nav_v8.world_prep 自动补齐、world 名从 SDF 读、"
                                          "几何 json 缺失时自动生成 —— 三台机器人与代码都不用改"),
        DeclareLaunchArgument("world_name", default_value=_pick(
            scene, v4["world_name"], v8["world_name"]),
                              description="SDF <world name>；create 的 -world 必须一致"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("gz_verbose", default_value="2",
                              description="gz 控制台详细度：2=常规；4=连 gzmsg 一起打（步态诊断要它）"),
        DeclareLaunchArgument("models_dir", default_value=models,
                              description="gz 模型资源目录（含 go2_legged / uav1 / uav2；狗的回退模型固定 go2_legged）"),
        DeclareLaunchArgument("platforms_cfg", default_value=_pick(
            scene, os.path.join(share, v4["platforms"]), os.path.join(share, v8["platforms"])),
                              description="平台注册表；它同时决定用哪份地图元数据"),
        DeclareLaunchArgument("geometry", default_value=_pick(
            scene, os.path.join(base, v4["geometry"]), os.path.join(base, v8["geometry"])),
                              description="RViz 三维厂房的几何源"),
        DeclareLaunchArgument("gas", default_value=_pick(scene, v4["gas"], v8["gas"]),
                              description="true -> 起 gaden_player；v8 读 plant_100m_v8、v4 读 plant_v4"),
        DeclareLaunchArgument("gas_scenario", default_value=_pick(
            scene, v4["gas_scenario"], v8["gas_scenario"]),
                              description="config/gas_scenarios.json 里的场景名；"
                                          "决定引擎/气源/风场/遮挡，空=用旧的内置源"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="true -> 起 rviz2，三台模型同屏"),
        DeclareLaunchArgument("sensors", default_value="true",
                              description="true -> 三台机器人各装一套传感器数学模型"),
        DeclareLaunchArgument("sensor_profile", default_value="ec",
                              description="ideal(透传真值) / fast(T90 5s) / ec(工业电化学) / mox / slow"),
        DeclareLaunchArgument("buildings", default_value="true",
                              description="true -> RViz 里显示三维厂房（Marker.CUBE/CYLINDER）"),
        DeclareLaunchArgument("plume", default_value="true",
                              description="true -> RViz 里显示三维气体扩散云团"),
        DeclareLaunchArgument("slam", default_value=_pick(scene, v4["slam"], v8["slam"]),
                              description="true -> 起 scan_mapper（/b2/scan 扫 2D 栅格 + /b2/points 扫 3D 体素）；"
                                          "只做感知演示与传感器自检，不参与导航决策"),
        DeclareLaunchArgument("gas_source", default_value=_pick(
            scene, v4["gas_source"], v8["gas_source"]),
                              description="传感器气体真值：gaden(OpenFOAM+GADEN) / synthetic(高斯) / topic / none"),
        DeclareLaunchArgument("plume_source", default_value=_pick(
            scene, v4["plume_source"], v8["plume_source"]),
                              description="RViz 云团数据源：gaden(真实场) / synthetic(高斯)"),
        DeclareLaunchArgument("gz_joints", default_value="",
                              description="留空=按 dog_backend 自动（ros2_control -> true）；"
                                          "true -> 狗关节角取自 gz，visual_bridge 不再发假站姿"),
        DeclareLaunchArgument("odor_service", default_value="/odor_value",
                              description="gaden_player 的浓度查询服务名"),
        DeclareLaunchArgument("wind_service", default_value="/wind_value",
                              description="gaden_player 的风速查询服务名；空串则用硬编码 4 m/s"),
        DeclareLaunchArgument("gaden_scene", default_value=_pick(
            scene, os.path.join(base, v4["gaden_scene"]),
            os.path.join(base, v8["gaden_scene"])),
                              description="scene yaml，用它的 simulations 顺序对齐物种通道"),
        DeclareLaunchArgument("plume_layers", default_value=_pick(
            scene, v4["plume_layers"], v8["plume_layers"]),
                              description="RViz 云团的四个采样层高 m，逗号分隔"),
        DeclareLaunchArgument("plume_cmin", default_value=_pick(
            scene, v4["plume_cmin"], v8["plume_cmin"]),
                              description="云团可见下限 ppm（对数色标起点）"),
        DeclareLaunchArgument("plume_cmax", default_value=_pick(
            scene, v4["plume_cmax"], v8["plume_cmax"]),
                              description="云团色标上限 ppm（源位量级）"),
        DeclareLaunchArgument("b2_at", default_value=_pick(
            scene, v4["b2_at"], v8["b2_at"]), description="机器狗出生点 x,y"),
        DeclareLaunchArgument("uav1_at", default_value=_pick(
            scene, v4["uav1_at"], v8["uav1_at"]), description="无人机 A 出生点 x,y"),
        DeclareLaunchArgument("uav2_at", default_value=_pick(
            scene, v4["uav2_at"], v8["uav2_at"]), description="无人机 B 出生点 x,y"),
        # 后端是**全局**的，不跟 scene 走：狗和飞机的模型资产只通过
        # GZ_SIM_RESOURCE_PATH 找 mesh，spawn 只用一个 world 名 + 坐标，
        # 与具体 world 无关。所以「v4 那套」对任何 world 都成立。
        DeclareLaunchArgument("dog_backend", default_value="ros2_control",
                              description="ros2_control = URDF + gz_quadruped_hardware + "
                                          "unitree_guide_controller（真机力矩 23.7/23.7/35.55，默认）；"
                                          "gz_plugin = 旧 SDF + System 插件（力矩 80/80/90，仅作回退）"),
        DeclareLaunchArgument("uav_backend", default_value="gz",
                              description="gz = 内置 MulticopterVelocityControl（默认）；"
                                          "px4 = PX4 飞控栈 + offboard（需先跑 scripts/px4_sitl_v4.sh）"),
        DeclareLaunchArgument("px4_uavs", default_value="uav1,uav2",
                              description="px4 后端接管哪些无人机；第 i 个对应 GCS 端口 14550+i"),
        DeclareLaunchArgument("gaden_project", default_value=_pick(
            scene, os.path.join(base, v4["gaden_project"]),
            os.path.join(base, v8["gaden_project"])),
                              description="gaden_player 的 projectPath（= 某个 "
                                          "environment_configurations/configN 目录）"),
        DeclareLaunchArgument("velocity_trim", default_value="true",
                              description="true = 用 odom 实测速度闭环修正 /<p>/cmd_vel"
                                          "（实测速度跟住指令）；false = 纯透传，做 A/B 基线"),
        gz, spawns, dog_rc_0, dog_rc_1, dog_rc_2,
        bridge, visuals, trims, navs, vis_bridge,
        gateway, sensors, buildings, plume, px4_backends, slam, gaden, rviz,
    ])


def _split(value, default):
    """把 'x,y' 形式的参数解析成 (x, y, z)；非法时回落到默认值。"""
    try:
        parts = [float(v) for v in str(value).split(",")]
        if len(parts) >= 2:
            z = parts[2] if len(parts) >= 3 else default[2]
            return parts[0], parts[1], z
    except (TypeError, ValueError):
        pass
    return default
