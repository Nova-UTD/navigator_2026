# Package:   voxel_3d
# Filename:  robot.launch.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""voxel_3d on the Ouster + ZED robot, live or from a rosbag (then use_sim_time:=true)."""
from pathlib import Path

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('voxel_3d'))
    params = str(share / 'config/robot.yaml')
    sim = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='voxel_3d', executable='cloud_to_base',
             parameters=[params, {'use_sim_time': sim}],
             remappings=[('cloud_in', '/ouster/points')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/voxel_3d.launch.py')),
            launch_arguments={'params_file': params, 'use_sim_time': sim}.items()),
    ])
