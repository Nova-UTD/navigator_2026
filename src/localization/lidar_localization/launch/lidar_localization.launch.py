"""Run lidar_localization on its own.

    ros2 launch lidar_localization lidar_localization.launch.py map_dir:=/maps/town02_gt          # CARLA
    ros2 launch lidar_localization lidar_localization.launch.py config:=1811 map_dir:=/maps/campus # 1811

config picks config/params.<config>.yaml: carla or 1811. map_dir is a map
written by `ros2 run lidar_localization build_map`.
"""

from os import path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def node(context):
    config = LaunchConfiguration('config').perform(context)
    map_dir = LaunchConfiguration('map_dir').perform(context)
    params = path.join(get_package_share_directory('lidar_localization'), 'config', f'params.{config}.yaml')
    if not path.isfile(params):
        raise RuntimeError(f'No params file {params}; config must be carla or 1811')
    if not map_dir:
        raise RuntimeError('map_dir:= is required (build one with: ros2 run lidar_localization build_map)')
    return [Node(package='lidar_localization', executable='lidar_localization_node', name='lidar_localization',
                 output='screen', parameters=[params, {'map_dir': map_dir}],
                 additional_env={'OMP_NUM_THREADS': '8'})]  # Open3D: one thread per core otherwise


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='carla', description='carla or 1811'),
        DeclareLaunchArgument('map_dir', default_value='', description='Prebuilt LiDAR map directory'),
        OpaqueFunction(function=node),
    ])
