# Package:   voxel_3d
# Filename:  cameras.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Camera models from CameraInfo and tf. Nothing about the cameras is hard-coded."""
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformException

from voxel_3d.core import Camera

from .convert import transform_to_matrix


class CameraBook:
    """Listens to every camera's CameraInfo and makes its Camera when asked."""

    def __init__(self, node, tf_buffer, base_frame, topics):
        """Topics: {camera name: CameraInfo topic}."""
        self._node, self._tf, self._base = node, tf_buffer, base_frame
        self.names = list(topics)
        self._info, self._built = {}, {}
        for name, topic in topics.items():
            node.create_subscription(CameraInfo, topic,
                                     lambda m, n=name: self._info.__setitem__(n, m),
                                     qos_profile_sensor_data)

    def get(self, name):
        """Return (Camera, '') or (None, why not)."""
        if name not in self.names:
            return None, f"unknown camera '{name}', expected one of {self.names}"
        info = self._info.get(name)
        if info is None:
            return None, f"no CameraInfo for '{name}' yet"
        frame = info.header.frame_id
        try:
            # Newest transform: the camera is bolted to the car, so its pose doesn't change.
            tf = self._tf.lookup_transform(self._base, frame, Time())
        except TransformException as e:
            return None, f'no transform {self._base} <- {frame}: {e}'
        pose = transform_to_matrix(tf.transform)
        old = self._built.get(name)
        # Rebuild only if something really changed, so the cached tables survive tf rounding.
        if old and old[0] == (tuple(info.k), info.width, info.height, frame) and np.allclose(
                old[1], pose, atol=1e-3):
            return old[2], ''
        camera = Camera(info.k, pose, info.width, info.height)
        self._built[name] = ((tuple(info.k), info.width, info.height, frame), pose, camera)
        if any(abs(d) > 1e-6 for d in info.d):
            self._node.get_logger().warning(
                f"camera '{name}' has lens distortion: give this library rectified images")
        return camera, ''
