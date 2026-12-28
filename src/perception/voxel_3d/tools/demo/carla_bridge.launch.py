# Package:   voxel_3d
# Filename:  carla_bridge.launch.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""CARLA bridge for the voxel_3d demo (runs in the carla_bridge container)."""
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('carla_spawn_objects')
    with open('/carla_interface/data/carla.urdf') as f:
        urdf = f.read()
    return LaunchDescription([
        Node(package='carla_ros_bridge', executable='bridge', name='carla_ros_bridge',
             parameters=[{'host': 'localhost', 'port': 2057, 'synchronous_mode': True,
                          'town': 'Town02', 'register_all_sensors': False,
                          'ego_vehicle_role_name': 'hero', 'timeout': 60.0,
                          # One full LiDAR turn per step
                          'fixed_delta_seconds': 0.1}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share + '/carla_spawn_objects.launch.py'),
            launch_arguments={
                'objects_definition_file': '/carla_interface/data/ego_config.json'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='carla_interface', executable='carla_lidar_processing_node'),
    ])
