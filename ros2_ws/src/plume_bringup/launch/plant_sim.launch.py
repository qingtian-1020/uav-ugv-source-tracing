#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plant_sim.launch.py -- 机器狗 + v8 厂区世界 + GADEN 三源气体场，一键启动。

    ros2 launch plume_bringup plant_sim.launch.py
    ros2 launch plume_bringup plant_sim.launch.py headless:=true
    ros2 launch plume_bringup plant_sim.launch.py patrol:=true
    ros2 launch plume_bringup plant_sim.launch.py patrol:=true loop:=true
    ros2 launch plume_bringup plant_sim.launch.py spawn_x:=24.0 spawn_y:=25.0

启动顺序（TimerAction 错峰，时间点是照 486 837 单元世界实测的加载耗时定的）
    gz sim (chemical_plant_v8_gz.world, 世界名 chemical_plant)
      +6 s   ros_gz_sim create    在 (spawn_x, spawn_y) 生成 b2_simple
      +7 s   ros_gz_bridge         /b2/{odom,cmd_vel,imu} + /clock
      +9 s   gaden_player          /odor_value /wind_value（v8 三源，1:1 实时回放）
      +11 s  plume_sensor          /plume/b2/{gas_ppm,wind,pose,detection}
      +11 s  patrol（可选）        航点巡航到 S1 源旁并停车

v8 与 v5 的差异（这就是本文件被重写的原因）
    * 世界：chemical_plant_v5.world -> chemical_plant_v8_gz.world
    * 世界名：chemical_plant_v5 -> chemical_plant（create 的 -world 必须对得上）
    * 气体工程：plant_100m（双源 POCl3/toluene）-> plant_100m_v8（三源 H2S/NH3/SO2）
    * 标签映射：label_map 显式传 propanol:H2S,methane:NH3,chlorine:SO2，
      不再依赖 plume_sensor.py 的默认值（默认值也是旧的）
    * 航点：v5 的 y=16/26/30 在 v8 里直接撞南墙（Y=18.5），按 v8_geometry.txt 重算

GADEN 侧不在这里启动
    产羽流分三步，通常分开跑：gaden_preprocessing（每环境一次） ->
    gaden_filament_simulator x N 气体（每源一次，慢） -> gaden_player（本文件只起这一步）。
    若第二步没跑过，player 会起来但 /odor_value 全返 0，先检查
    scenes/scene1.yaml 里的每个 simulation 是否都有 result/ 目录。

三个容易踩的点
    * gaden_player 的可执行名叫 player，不叫 gaden_player
    * player 必须给 playbackID，否则 loadNodeParameters() 找不到 occupancyFile 直接退出
    * player_freq 0.5 才是 1:1 实时（GADEN 迭代步长 2 s），调大会变速但浓度不变

本文件故意不发布 map->odom 静态变换
    用 OctoMap / SLAM 时 map->odom 由你的建图节点提供；这里再发一个恒等变换会打架。
    gz 的 odom 系与厂区世界系（西南角 ENU）重合，所以纯仿真下 odom 即真值。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("plume_bringup")

    base_dir = os.environ.get("UAV_DOG_BASE", os.path.expanduser("~/uav_dog_plume"))

    default_world = os.path.join(base_dir, "worlds",
                                 "chemical_plant_v8_gz.world")
    default_models = os.path.join(base_dir, "models")
    default_b2 = os.path.join(default_models, "b2_simple", "model.sdf")
    default_project = os.path.join(
        base_dir, "gaden_projects", "plant_100m_v8",
        "environment_configurations", "config1")

    world = LaunchConfiguration("world")
    world_name = LaunchConfiguration("world_name")
    models_dir = LaunchConfiguration("models_dir")
    b2_sdf = LaunchConfiguration("b2_sdf")
    project = LaunchConfiguration("gaden_project")
    scene = LaunchConfiguration("playback_id")
    player_freq = LaunchConfiguration("player_freq")
    headless = LaunchConfiguration("headless")
    use_patrol = LaunchConfiguration("patrol")
    loop = LaunchConfiguration("loop")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")

    # gz has to be able to resolve model://b2_simple, hence the resource path.
    gz_env = {"GZ_SIM_RESOURCE_PATH": models_dir}

    # Two variants instead of splicing an empty string into the argument list:
    # `gz sim -s ""  world` would be parsed as a bogus world name.
    # b2_simple carries only an IMU, so no --headless-rendering is needed here
    # (that flag is only required by gpu_lidar / camera sensors).
    gz_sim_headless = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", "-v", "2", world],
        output="screen",
        additional_env=gz_env,
        condition=IfCondition(
            PythonExpression(["'", headless, "' == 'true'"])),
    )
    gz_sim_gui = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-v", "2", world],
        output="screen",
        additional_env=gz_env,
        condition=IfCondition(
            PythonExpression(["'", headless, "' != 'true'"])),
    )

    # 6 s, not 3 s: the v8 world has 91 collision primitives and takes a few
    # seconds to come up; asking for the create service before
    # /world/<name>/create exists fails the whole spawn.
    spawn_b2 = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-world", world_name,
                           "-file", b2_sdf,
                           "-name", "b2_simple",
                           "-x", spawn_x, "-y", spawn_y, "-z", "0.05"],
                output="screen",
            )
        ],
    )

    bridge = TimerAction(
        period=7.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["--ros-args", "-p",
                           "config_file:=" + os.path.join(
                               pkg_share, "config", "gz_bridge.yaml")],
                output="screen",
            )
        ],
    )

    gaden_player = TimerAction(
        period=9.0,
        actions=[
            Node(
                package="gaden_player",
                executable="player",
                name="gaden_player",
                parameters=[{"projectPath": project,
                             "playbackID": scene,
                             "player_freq": player_freq}],
                output="screen",
            )
        ],
    )

    plume_sensor = TimerAction(
        period=11.0,
        actions=[
            Node(
                package="plume_bringup",
                executable="plume_sensor",
                name="plume_sensor",
                parameters=[{
                    "robot": "b2",
                    "odom_topic": "/b2/odom",
                    "rate": 5.0,
                    "z_offset": 0.35,
                    "threshold_ppm": 1.0,
                    # v8 三源：GADEN 枚举名 -> 真实物种。必须与
                    # docs/scene_meta.json 的 sources[].gaden_gastype_name 一致。
                    "label_map": "propanol:H2S,methane:NH3,chlorine:SO2",
                }],
                output="screen",
            )
        ],
    )

    # 路线按 worlds/v8_geometry.txt 的实测几何排（车体 0.7x0.4 m）：
    #   south gate  fence_south_1 止于 x=39.40，gate_post_e 起于 x=46.00 -> 净宽 x 40-46
    #   access road road_access_ns 在 x=43（南门正对）
    #   西侧通道    围栏 x 0-0.5 与车间西墙 x 10-10.5 之间，净宽 9.5 m
    #   S1 门洞     prod_wall_W_lintel1 = x 10-10.5 / y 21-24 / z 3-7，
    #               即地面层 y 21-24 是 3 m 宽、3 m 高的门洞（不是实墙）
    #   房间 3      南墙 y 18-18.5 无门，东侧 prod_div_C_s(x 29.7) 无门，
    #               北侧门洞 x 14-18 —— 所以从南门进来绕不进去，必须走西门
    patrol = Node(
        package="plume_bringup",
        executable="patrol",
        name="patrol",
        condition=IfCondition(use_patrol),
        parameters=[{
            "odom_topic": "/b2/odom",
            "cmd_topic": "/b2/cmd_vel",
            "waypoints": [43.0, 3.0,      # 南门内，access road 上
                          20.0, 3.0,      # 沿车间南侧向西
                          8.0, 6.0,       # 切到围栏与西墙之间
                          8.0, 22.5,      # 北上对正西门（门洞 y 21-24）
                          13.0, 22.5,     # 穿门洞进入房间 3
                          24.0, 25.0],    # S1 源旁停车采样
            "tolerance": 0.6,             # 门洞净宽 3 m，1 m 容差容易贴墙
            "max_linear": 1.2,
            "loop": loop,
        }],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("world_name", default_value="chemical_plant",
                              description="SDF <world name=>，create 的 -world "
                                          "必须与此一致"),
        DeclareLaunchArgument("models_dir", default_value=default_models),
        DeclareLaunchArgument("b2_sdf", default_value=default_b2),
        DeclareLaunchArgument("gaden_project", default_value=default_project,
                              description="要指到 environment_configurations/"
                                          "config1 这一层"),
        DeclareLaunchArgument("playback_id", default_value="scene1",
                              description="scenes/ 下要回放的场景名"),
        DeclareLaunchArgument("player_freq", default_value="0.5",
                              description="0.5 = 1:1 实时（GADEN 迭代步长 2 s）"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="true -> gz server only, no GUI"),
        DeclareLaunchArgument("patrol", default_value="false",
                              description="true -> 沿内置路线开到 S1 源旁"),
        DeclareLaunchArgument("loop", default_value="false",
                              description="patrol 到终点后是否循环"),
        DeclareLaunchArgument("spawn_x", default_value="43.0",
                              description="南门内 access road 上"),
        DeclareLaunchArgument("spawn_y", default_value="3.0"),
        gz_sim_headless,
        gz_sim_gui,
        spawn_b2,
        bridge,
        gaden_player,
        plume_sensor,
        patrol,
    ])
