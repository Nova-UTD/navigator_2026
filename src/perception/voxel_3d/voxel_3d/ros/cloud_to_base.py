# Package:   voxel_3d
# Filename:  cloud_to_base.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Puts a real LiDAR's cloud in base_link, without the car's own body, as /lidar."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from . import convert


class CloudToBase(Node):
    """
    Robot only. cloud_in (the LiDAR's own frame) -> /lidar (base_link).

    Points on the robot's own body are removed, or it would see itself as an obstacle.
    """

    def __init__(self):
        super().__init__('cloud_to_base')
        self.base = self.declare_parameter('base_frame', 'base_link').value
        # x_min, y_min, x_max, y_max of the car's body in base_frame, metres
        self.body = self.declare_parameter('body', [0.0, 0.0, 0.0, 0.0]).value
        self.min_range = self.declare_parameter('min_range', 0.3).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, '/lidar', 10)
        self.create_subscription(PointCloud2, 'cloud_in', self.callback, qos_profile_sensor_data)

    def callback(self, msg):
        """Move one cloud to base_link and cut out the body."""
        try:
            pose = convert.transform_to_matrix(self.tf.lookup_transform(
                self.base, msg.header.frame_id, Time()).transform)
        except TransformException as e:
            self.get_logger().warning(f'no LiDAR position yet: {e}', throttle_duration_sec=2.0)
            return
        p = convert.cloud_to_xyz(msg)
        p = p[np.linalg.norm(p, axis=1) > self.min_range]  # no return is sent as (0, 0, 0)
        p = p @ pose[:3, :3].T + pose[:3, 3]
        x0, y0, x1, y1 = self.body
        p = p[~((p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1))]
        msg.header.frame_id = self.base
        self.pub.publish(convert.xyz_to_cloud(p, msg.header, intensity=True))


def main():
    rclpy.init()
    node = CloudToBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
