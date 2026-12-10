#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dispersion_v8.launch.py  --  play the three-source scene for chemical_plant_v8

    ros2 launch <this file>                      # player only (interactive)
    ros2 launch <this file> with_player:=false   # nothing (for composition)
    ros2 launch <this file> player_freq:=5.0

The filament simulations are NOT started here: they are batch jobs whose output
is written once and then replayed, so they belong in
scripts/v8/run_gaden_v8.sh (stage "simulate").  Starting them from a launch
file would re-run 3 x 180 s of physics every time the scene is opened.

Colours come from the playback scene, not from this file:
    environment_configurations/config1/scenes/scene1.yaml
      S1 H2S red  [1.00, 0.15, 0.15]
      S2 NH3 blue [0.15, 0.40, 1.00]
      S3 SO2 green[0.15, 0.80, 0.30]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_CFG = os.path.expanduser(
    "~/uav_dog_plume/gaden_projects/plant_100m_v8/environment_configurations/config1")


def _nodes(context):
    cfg = LaunchConfiguration("projectPath").perform(context)
    scene = LaunchConfiguration("playbackID").perform(context)
    freq = float(LaunchConfiguration("player_freq").perform(context))
    if LaunchConfiguration("with_player").perform(context).lower() != "true":
        return []
    return [Node(
        package="gaden_player",
        executable="player",
        name="gaden_player_v8",
        output="screen",
        parameters=[{"projectPath": cfg,
                     "playbackID": scene,
                     "player_freq": freq}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("projectPath", default_value=DEFAULT_CFG,
                              description="GADEN configuration directory (config1)"),
        DeclareLaunchArgument("playbackID", default_value="scene1",
                              description="scene file name without .yaml"),
        DeclareLaunchArgument("player_freq", default_value="2.0",
                              description="playback rate [Hz]"),
        DeclareLaunchArgument("with_player", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
