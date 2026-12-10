#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""uav_gas_v8.launch.py -- 无人机 + 气体场 + 三维观察台 + 出图存档台，一键启动。

    ros2 launch plume_bringup uav_gas_v8.launch.py
    ros2 launch plume_bringup uav_gas_v8.launch.py gpu:=false        # 显卡异常时回退软件渲染
    ros2 launch plume_bringup uav_gas_v8.launch.py gpu_adapter:="NVIDIA GeForce RTX 5060"
    ros2 launch plume_bringup uav_gas_v8.launch.py headless:=true
    ros2 launch plume_bringup uav_gas_v8.launch.py rviz:=false dashboard:=false ste:=false

GPU 渲染为什么要在这里下发
    WSL2 里 GPU 直通（/dev/dxg + /usr/lib/wsl/lib/libcuda.so）默认只服务计算；
    OpenGL 走 Mesa，Mesa 的 d3d12 后端只有在 GALLIUM_DRIVER / 
    MESA_D3D12_DEFAULT_ADAPTER_NAME 指对时才启用，否则静默落到 llvmpipe
    （CPU 软件光栅化）。现象就是：nvidia-smi 正常，但 gz GUI 与 rviz2 只有
    几帧。launch 级下发保证 gz sim / rviz2 / 仪表盘都继承同一份环境。
    gpu:=false 时不设这些变量，交给系统默认（等同旧行为）。

启动顺序（TimerAction 错峰）
    gz sim (chemical_plant_v8_uav.world, 含跟随相机 GUI 插件)
      +6 s  ros_gz_bridge      gz 话题 <-> ROS 2
      +7 s  gaden_player       /odor_value /wind_value（v8 三源，1:1 实时回放）
      +8 s  ste_estimator      粒子滤波源项反演 -> /ste/*
      +9 s  plume_sensor       无人机位置采样 -> /plume/uav/*（含传感器模型量测通道）
      +9.5 s uav_trail         轨迹 / 采样点 / 姿态 marker + tf
      +9.5 s plume_volume      多层羽流点云（三维观察台的主视觉）
      +9.7 s gas_display       真值 vs 量测双通道柱状/文字 -> /uav/gas_compare
      +10.5 s plume_dashboard  三面板出图存档台（可选）
      +11.5 s rviz2            固定帧 map、Orbit 视角（可选）
    静态 tf map->odom 恒等（两套坐标系原点重合：厂区西南角 ENU）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("plume_bringup")
    base_dir = os.environ.get("UAV_DOG_BASE",
                              os.path.expanduser("~/uav_dog_plume"))

    world = os.path.join(base_dir, "worlds", "chemical_plant_v8_uav.world")
    project = os.path.join(base_dir, "gaden_projects", "plant_100m_v8",
                           "environment_configurations", "config1")
    bridge_cfg = os.path.join(pkg_share, "config", "gz_bridge_uav.yaml")
    rviz_cfg = os.path.join(pkg_share, "rviz", "uav_gas_v8.rviz")

    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("rviz")
    use_dash = LaunchConfiguration("dashboard")
    use_ste = LaunchConfiguration("ste")
    player_freq = LaunchConfiguration("player_freq")
    gpu = LaunchConfiguration("gpu")
    gpu_adapter = LaunchConfiguration("gpu_adapter")
    sensor_model = LaunchConfiguration("sensor_model")
    ste_species = LaunchConfiguration("ste_species")

    # ---- GPU：让 OpenGL 走 d3d12 后端，而不是 llvmpipe ----
    gpu_env = [
        SetEnvironmentVariable("MESA_D3D12_DEFAULT_ADAPTER_NAME", gpu_adapter,
                               condition=IfCondition(gpu)),
        SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12",
                               condition=IfCondition(gpu)),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "0",
                               condition=IfCondition(gpu)),
    ]

    gz_gui = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-v", "2", world],
        output="screen",
        condition=UnlessCondition(headless))
    gz_headless = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", "--headless-rendering", "-v", "2", world],
        output="screen",
        condition=IfCondition(headless))

    bridge = ExecuteProcess(
        cmd=[os.path.join("/opt/ros/jazzy/lib/ros_gz_bridge",
                          "parameter_bridge"),
             "--ros-args", "-p", "config_file:=%s" % bridge_cfg],
        output="screen")

    player = Node(
        package="gaden_player", executable="player", output="screen",
        parameters=[{
            "projectPath": project,
            "playbackID": "scene1",
            "player_freq": player_freq,
        }])

    # STE 吃传感器量测通道（gas_meas），不再直接吃真值：
    #   gas_topic=/plume/uav/gas_meas + species=<ste_species>
    #   pose_topic/status_topic 由节点按 gas_topic 自动推导
    #   （pose_eff_<species> 滞后补偿位姿 + status 饱和/LOD 状态位）
    #   lod_ppm=-2.0 -> 节点内 SENSOR_PRESETS 查表（H2S 0.9/NH3 1.5/SO2 0.6）
    ste = Node(
        package="plume_bringup", executable="ste_estimator", output="screen",
        condition=IfCondition(use_ste),
        parameters=[{
            "rate": 1.0,
            "n_particles": 600,
            "show_truth": True,
            "species": ste_species,
            "gas_topic": "/plume/uav/gas_meas",
            "lod_ppm": -2.0,
            "logQ_max": 9.0,
            "forget_tau": 120.0,
        }])

    sensor = Node(
        package="plume_bringup", executable="plume_sensor", output="screen",
        parameters=[{
            "robot": "uav",
            "odom_topic": "/uav/odom",
            "z_offset": 0.0,
            "rate": 5.0,
            "threshold_ppm": 1.0,
            "label_map": "propanol:H2S,methane:NH3,chlorine:SO2",
            # 传感器数学模型（ec 档：T90=10/30/15 s，量程 100 ppm）。
            # 真值话题 /plume/uav/gas_ppm 不受影响，RViz/仪表盘双通道对照。
            "sensor_model": sensor_model,
            "sensor_profile": "ec",
            "sensor_species": "H2S,NH3,SO2",
        }])

    trail = Node(
        package="plume_bringup", executable="uav_trail", output="screen")

    # 真值 vs 量测双通道对比显示（柱状 + 文字，跟随飞机）
    gas_disp = Node(
        package="plume_bringup", executable="gas_display", output="screen")

    volume = Node(
        package="plume_bringup", executable="plume_volume", output="screen",
        parameters=[{
            "z_mode": "drone",
            "rate": 2.0,
            "step": 2.5,
            "layers": 5,
            "layer_spacing": 3.0,
        }])

    dashboard = Node(
        package="plume_bringup", executable="plume_dashboard", output="screen",
        condition=IfCondition(use_dash),
        parameters=[{"z_mode": "drone", "rate": 1.0, "step": 2.5}])

    rviz = Node(
        package="rviz2", executable="rviz2", output="screen",
        arguments=["-d", rviz_cfg],
        condition=IfCondition(use_rviz))

    static_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        output="screen")

    delayed = lambda sec, obj: TimerAction(period=sec, actions=[obj])  # noqa: E731

    # 注意顺序：DeclareLaunchArgument 必须排在最前，否则 SetEnvironmentVariable
    # 的 IfCondition(gpu) 求值时 'gpu' 还没声明，launch 直接抛
    # "launch configuration 'gpu' does not exist"。
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("dashboard", default_value="true"),
        DeclareLaunchArgument("ste", default_value="true"),
        DeclareLaunchArgument("player_freq", default_value="0.5"),
        DeclareLaunchArgument("gpu", default_value="true"),
        DeclareLaunchArgument("gpu_adapter", default_value="NVIDIA"),
        DeclareLaunchArgument("sensor_model", default_value="true"),
        DeclareLaunchArgument("ste_species", default_value="H2S"),
    ] + gpu_env + [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               "%s/models:%s" % (base_dir, base_dir)),
        gz_gui,
        gz_headless,
        delayed(6.0, bridge),
        delayed(7.0, player),
        delayed(8.0, ste),
        delayed(9.0, sensor),
        delayed(9.5, trail),
        delayed(9.5, volume),
        delayed(9.7, gas_disp),
        delayed(10.5, dashboard),
        delayed(11.5, rviz),
        static_tf,
    ])
