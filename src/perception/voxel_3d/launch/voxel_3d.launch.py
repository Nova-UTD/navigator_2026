# Package:   voxel_3d
# Filename:  voxel_3d.launch.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Runs voxel_3d with the ground filter it needs. Something must publish /lidar and tf."""
from pathlib import Path

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    params = Path(get_package_share_directory('voxel_3d')) / 'config/params.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(params)),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        SetParameter('use_sim_time', LaunchConfiguration('use_sim_time')),
        Node(package='lidar_ground_filter', executable='lidar_ground_filter',
             parameters=[{'sensitivity': 0.13}]),
        Node(package='voxel_3d', executable='voxel_3d',
             parameters=[LaunchConfiguration('params_file')], output='screen'),
    ])
